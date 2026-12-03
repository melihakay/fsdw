"""Headless simulation runner wrapping the C++20 _fsw_core pybind11 engine."""

from __future__ import annotations

import datetime as dt
import hashlib
import json
import platform
import subprocess
import sys
from pathlib import Path
from typing import Any

import yaml

from fsw.mcap_writer import McapWriter
from fsw.metrics import evaluate_mcap_run
from fsw.report import render_html_report

REPO_ROOT = Path(__file__).resolve().parents[2]


def _import_core() -> Any:
    """Locate and import the compiled _fsw_core pybind11 module."""
    candidates = [
        REPO_ROOT / "core/build",
        REPO_ROOT / "build/core",
    ]
    for c in candidates:
        if c.exists() and str(c) not in sys.path:
            sys.path.insert(0, str(c))
    import _fsw_core  # type: ignore[import-not-found]

    return _fsw_core


def _git_sha() -> str:
    try:
        out = subprocess.check_output(
            ["git", "-C", str(REPO_ROOT), "rev-parse", "--short=7", "HEAD"],
            stderr=subprocess.DEVNULL,
            text=True,
        ).strip()
        if out:
            return out
    except Exception:
        pass
    return "0000000"


def _arch_name() -> str:
    m = platform.machine().lower()
    if m in ("aarch64", "arm64"):
        return "arm64"
    return "amd64"


def _color_from_str(core: Any, s: str) -> Any:
    return {
        "blue": core.ConeColor.BLUE,
        "yellow": core.ConeColor.YELLOW,
        "orange_small": core.ConeColor.ORANGE_SMALL,
        "orange_large": core.ConeColor.ORANGE_LARGE,
    }.get(s, core.ConeColor.UNKNOWN)


def _color_to_str(core: Any, c: Any) -> str:
    return {
        core.ConeColor.BLUE: "blue",
        core.ConeColor.YELLOW: "yellow",
        core.ConeColor.ORANGE_SMALL: "orange_small",
        core.ConeColor.ORANGE_LARGE: "orange_large",
    }.get(c, "unknown")


def load_track(core: Any, path: Path) -> tuple[Any, dict[str, Any]]:
    raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    t = core.Track()
    t.name = raw["name"]
    t.discipline = raw["discipline"]
    t.closed_loop = bool(raw.get("closed_loop", False))

    sp = core.Pose6Dof()
    sp.x = float(raw["start_pose"]["x"])
    sp.y = float(raw["start_pose"]["y"])
    sp.yaw = float(raw["start_pose"]["yaw"])
    t.start_pose = sp

    lines = []
    for tl in raw.get("timing_lines", []):
        line = core.TimingLine()
        line.name = tl["name"]
        line.role = tl["role"]
        line.p1 = core.Vec2(float(tl["p1"]["x"]), float(tl["p1"]["y"]))
        line.p2 = core.Vec2(float(tl["p2"]["x"]), float(tl["p2"]["y"]))
        lines.append(line)
    t.timing_lines = lines

    cones = []
    for c in raw.get("cones", []):
        cone = core.Cone()
        cone.id = int(c["id"])
        cone.x = float(c["x"])
        cone.y = float(c["y"])
        cone.z = float(c.get("z", 0.0))
        cone.color = _color_from_str(core, c["color"])
        cones.append(cone)
    t.cones = cones

    t.centerline = [core.Vec2(float(p["x"]), float(p["y"])) for p in raw.get("centerline", [])]
    return t, raw


def load_rules(core: Any, path: Path, discipline: str) -> tuple[Any, dict[str, Any]]:
    raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    disc = raw["disciplines"][discipline]
    geom = raw["cone_geometry"]
    asm = raw["as_state_machine"]
    sc_raw = disc["scoring"]

    r = core.DisciplineRules()
    r.discipline = discipline
    r.laps = int(disc["laps"])
    r.separate_exploration_lap = bool(disc.get("separate_exploration_lap", False))
    r.cone_hit_penalty_s = float(disc["cone_hit_penalty_s"])
    r.off_course_penalty_s = float(disc["off_course_penalty_s"])
    r.off_course_is_dnf = bool(disc.get("off_course_is_dnf", False))
    r.dnf_timeout_s = float(disc["dnf_timeout_s"])

    saf = disc["stop_after_finish"]
    r.stop_required = bool(saf["required"])
    r.stop_max_distance_m = float(saf["max_distance_m"])
    r.stop_max_time_s = float(saf["max_time_s"])
    r.stop_max_speed_m_s = float(saf["max_speed_m_s"])

    r.small_cone_radius_m = float(geom["small_radius_m"])
    r.large_cone_radius_m = float(geom["large_radius_m"])
    r.min_ready_dwell_s = float(asm["min_ready_dwell_s"])
    r.max_ebs_reaction_ms = float(asm["max_ebs_reaction_ms"])

    sc = core.ScoringConfig()
    sc.formula = str(sc_raw["formula"])
    sc.max_points = float(sc_raw["max_points"])
    sc.p_min_ratio = float(sc_raw["p_min_ratio"])
    sc.t_max_factor = float(sc_raw["t_max_factor"])
    sc.per_lap_bonus_points = float(sc_raw.get("per_lap_bonus_points", 0.0))
    sc.unsafe_stop_is_dq = bool(sc_raw.get("unsafe_stop_is_dq", True))
    sc.unsafe_stop_penalty_points = float(sc_raw.get("unsafe_stop_penalty_points", 0.0))
    sc.reference_t_min_s = float(sc_raw.get("reference_t_min_s", 0.0))
    r.scoring = sc
    return r, raw


def load_vehicle_profile(core: Any, path: Path) -> tuple[Any, Any, dict[str, Any]]:
    raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    act = raw["actuation"]

    vp = core.VehicleParams()
    if "max_steering_angle_rad" in act:
        vp.max_steering_angle_rad = float(act["max_steering_angle_rad"])
    if "max_steering_rate_rad_s" in act:
        vp.max_steering_rate_rad_s = float(act["max_steering_rate_rad_s"])
    if "max_accel_m_s2" in act:
        vp.max_accel_m_s2 = float(act["max_accel_m_s2"])
    if "max_decel_m_s2" in act:
        vp.max_decel_m_s2 = float(act["max_decel_m_s2"])
    if "max_drive_torque_nm" in act:
        vp.max_drive_torque_nm = float(act["max_drive_torque_nm"])

    sc = core.SensorNoiseConfig()
    for s in raw.get("sensors", []):
        if s["type"] == "imu" and "noise" in s:
            n = s["noise"]
            sc.gyro_arw = float(n.get("gyro_arw", sc.gyro_arw))
            sc.gyro_bias_rw = float(n.get("gyro_bias_rw", sc.gyro_bias_rw))
            sc.accel_vrw = float(n.get("accel_vrw", sc.accel_vrw))
            sc.accel_bias_rw = float(n.get("accel_bias_rw", sc.accel_bias_rw))
        if s["type"] == "gnss" and "lever_arm" in s:
            la = s["lever_arm"]
            sc.gnss_lever_arm = core.Vec3(float(la["x"]), float(la["y"]), float(la["z"]))
    return vp, sc, raw


def run_simulation(
    track_path: Path,
    rules_path: Path,
    profile_path: Path,
    output_dir: Path,
    seed: int = 7,
    target_speed: float = 16.0,
    max_lat_accel: float = 8.0,
    max_sim_time_s: float = 60.0,
    run_id: str | None = None,
    dynamics_backend: str | None = None,
) -> dict[str, Any]:
    core = _import_core()

    track, track_raw = load_track(core, track_path)
    discipline = track_raw["discipline"]
    rules, rules_raw = load_rules(core, rules_path, discipline)
    vp, sensor_cfg, profile_raw = load_vehicle_profile(core, profile_path)

    af = core.AutoFollowConfig()
    af.target_speed_m_s = float(target_speed)
    af.max_lateral_accel_m_s2 = float(max_lat_accel)
    af.max_accel_m_s2 = vp.max_accel_m_s2
    af.max_decel_m_s2 = vp.max_decel_m_s2
    af.max_steering_rad = vp.max_steering_angle_rad
    af.wheelbase_m = vp.wheelbase_m

    oc = core.OrchestratorConfig()
    oc.dynamics_backend = dynamics_backend or profile_raw["dynamics"]["backend"]
    oc.clock_mode = core.ClockMode.STEP_SYNCED
    oc.drive_mode = core.DriveMode.AUTO_FOLLOW
    oc.perception_mode = core.PerceptionMode.RAW
    oc.steering_delay_ms = float(profile_raw["actuation"]["steering_delay_ms"])
    oc.brake_delay_ms = float(profile_raw["actuation"]["brake_delay_ms"])
    oc.drive_delay_ms = float(profile_raw["actuation"].get("drive_delay_ms", 15.0))
    oc.seed = int(seed)
    oc.start_immediately = True

    orch = core.Orchestrator(track, rules, vp, sensor_cfg, af, oc)

    now_utc = dt.datetime.now(dt.timezone.utc)
    if run_id is None:
        run_id = f"r-{now_utc.strftime('%Y-%m-%d-%H%M%S')}"
    run_dir = output_dir / run_id
    run_dir.mkdir(parents=True, exist_ok=True)
    mcap_path = run_dir / "run.mcap"
    metadata_path = run_dir / "metadata.json"
    report_path = run_dir / "report.html"

    spec_version = (REPO_ROOT / "spec/VERSION").read_text(encoding="utf-8").strip()

    trajectory: list[tuple[float, float, float]] = []
    all_laps: list[dict[str, Any]] = []
    all_events: list[dict[str, Any]] = []

    with McapWriter(mcap_path) as writer:
        writer.add_metadata(
            "fsw.run",
            {
                "run_id": run_id,
                "spec_version": spec_version,
                "track": track.name,
                "discipline": discipline,
                "seed": str(seed),
            },
        )
        ch_gt_odom = writer.register_json_channel("/fsw/ground_truth/odometry", "nav_msgs/Odometry")
        ch_cmd = writer.register_json_channel("/fsw/control/command", "fsw_msgs/ControlCommand")
        ch_wheels = writer.register_json_channel("/fsw/vehicle/wheel_speeds", "fsw_msgs/WheelSpeeds")
        ch_imu = writer.register_json_channel("/fsw/sensors/imu_main/data", "sensor_msgs/Imu")
        ch_race = writer.register_json_channel("/fsw/race/state", "fsw_msgs/RaceState")
        ch_events = writer.register_json_channel("/fsw/race/events", "fsw_msgs/RaceEvent")
        ch_laps = writer.register_json_channel("/fsw/race/laps", "fsw_msgs/LapResult")

        max_steps = int(round(max_sim_time_s / oc.control_dt_s))
        last_step = None
        for seq in range(max_steps):
            step_out = orch.step()
            last_step = step_out
            t_ns = int(round(step_out.sim_time * 1e9))

            gt = step_out.ground_truth
            trajectory.append((gt.pose.x, gt.pose.y, gt.vx))

            writer.write_json_message(
                ch_gt_odom,
                t_ns,
                {
                    "time": step_out.sim_time,
                    "x": gt.pose.x,
                    "y": gt.pose.y,
                    "z": gt.pose.z,
                    "roll": gt.pose.roll,
                    "pitch": gt.pose.pitch,
                    "yaw": gt.pose.yaw,
                    "vx": gt.vx,
                    "vy": gt.vy,
                    "yaw_rate": gt.yaw_rate,
                },
                sequence=seq,
            )
            writer.write_json_message(
                ch_cmd,
                t_ns,
                {
                    "stamp": step_out.applied_command.stamp,
                    "steering_angle": step_out.applied_command.steering_angle,
                    "acceleration": step_out.applied_command.acceleration,
                },
                sequence=seq,
            )
            writer.write_json_message(
                ch_wheels,
                t_ns,
                {
                    "fl": gt.wheels.fl_rad_s,
                    "fr": gt.wheels.fr_rad_s,
                    "rl": gt.wheels.rl_rad_s,
                    "rr": gt.wheels.rr_rad_s,
                },
                sequence=seq,
            )
            writer.write_json_message(
                ch_imu,
                t_ns,
                {
                    "ax": step_out.imu.linear_acceleration.x,
                    "ay": step_out.imu.linear_acceleration.y,
                    "az": step_out.imu.linear_acceleration.z,
                    "gx": step_out.imu.angular_velocity.x,
                    "gy": step_out.imu.angular_velocity.y,
                    "gz": step_out.imu.angular_velocity.z,
                },
                sequence=seq,
            )
            writer.write_json_message(
                ch_race,
                t_ns,
                {
                    "status": step_out.race.status.name,
                    "as_state": step_out.race.as_state.name,
                    "current_lap": step_out.race.current_lap,
                    "elapsed_time": step_out.race.elapsed_time,
                    "cones_hit": step_out.race.cones_hit,
                    "off_course_count": step_out.race.off_course_count,
                    "penalty_time": step_out.race.penalty_time,
                    "progress": step_out.race.progress,
                },
                sequence=seq,
            )

            for ev in step_out.new_events:
                ev_dict = {
                    "time": ev.time,
                    "type": ev.type.name,
                    "cone_id": ev.cone_id,
                    "penalty_seconds": ev.penalty_seconds,
                    "x": ev.location.x,
                    "y": ev.location.y,
                    "details": ev.details,
                }
                all_events.append(ev_dict)
                writer.write_json_message(ch_events, int(round(ev.time * 1e9)), ev_dict)

            for lap in step_out.new_laps:
                lap_dict = {
                    "lap_number": lap.lap_number,
                    "is_exploration_lap": lap.is_exploration_lap,
                    "lap_time": lap.lap_time,
                    "cones_hit": lap.cones_hit,
                    "off_course_count": lap.off_course_count,
                    "penalty_time": lap.penalty_time,
                    "valid": lap.valid,
                }
                all_laps.append(lap_dict)
                writer.write_json_message(ch_laps, t_ns, lap_dict)

            if orch.is_done():
                break

    mcap_sha256 = hashlib.sha256(mcap_path.read_bytes()).hexdigest()
    final_race = orch.race_summary()
    summary = {
        "status": final_race.status.name,
        "as_state": final_race.as_state.name,
        "current_lap": final_race.current_lap,
        "total_laps": final_race.total_laps,
        "elapsed_time": final_race.elapsed_time,
        "cones_hit": final_race.cones_hit,
        "off_course_count": final_race.off_course_count,
        "penalty_time": final_race.penalty_time,
        "corrected_time": final_race.corrected_time,
        "score": final_race.score,
        "stopped_cleanly": final_race.stopped_cleanly,
        "steps": orch.step_count(),
        "sim_time": orch.sim_time(),
    }

    metadata = {
        "run_id": run_id,
        "spec_version": spec_version,
        "created_at": now_utc.strftime("%Y-%m-%dT%H:%M:%SZ"),
        "source": "sim",
        "loop": "sil",
        "clock": "step_synced",
        "ros_distro": profile_raw["ros_distro"],
        "drive_mode": "auto_follow",
        "perception_mode": "raw",
        "ecu": profile_raw["ecu"]["mode"],
        "recording": profile_raw["recording_profile"],
        "camera_transport": "none",
        "stack": {
            "name": "fsw-auto-follow",
            "git_sha": _git_sha(),
        },
        "vehicle_profile": {
            "id": profile_raw["profile"],
            "version": int(profile_raw["version"]),
            "sha256": hashlib.sha256(profile_path.read_bytes()).hexdigest(),
        },
        "scenario": {
            "track": track.name,
            "discipline": discipline,
            "rules": f"{rules_raw['competition']}-{rules_raw['year']}",
            "weather": "clear",
            "seed": int(seed),
            "faults": [],
        },
        "platform": {
            "arch": _arch_name(),
            "cpu": platform.processor() or platform.machine(),
        },
        "simulator": {
            "version": "0.1.0",
            "dynamics": orch.dynamics_backend_name(),
            "lidar_raycaster": "fsw-headless-raycaster",
            "carla": None,
        },
        "artifacts": {
            "mcap": str(mcap_path),
            "report": str(report_path),
            "mcap_sha256": mcap_sha256,
        },
    }
    metadata_path.write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")

    cl_pts = [(float(p["x"]), float(p["y"])) for p in track_raw.get("centerline", [])]
    metrics = evaluate_mcap_run(mcap_path, centerline=cl_pts, closed_loop=bool(track.closed_loop))
    metrics_path = run_dir / "metrics.json"
    metrics_path.write_text(json.dumps(metrics, indent=2) + "\n", encoding="utf-8")

    live_cones = [
        {
            "id": c.id,
            "x": c.x,
            "y": c.y,
            "color": _color_to_str(core, c.color),
            "knocked_over": c.knocked_over,
        }
        for c in orch.live_cones()
    ]
    render_html_report(report_path, metadata, summary, live_cones, trajectory, all_laps, all_events, metrics=metrics)

    return {
        "run_dir": str(run_dir),
        "mcap": str(mcap_path),
        "metadata": str(metadata_path),
        "metrics_path": str(metrics_path),
        "report": str(report_path),
        "summary": summary,
        "metrics": metrics,
        "metadata_obj": metadata,
    }
