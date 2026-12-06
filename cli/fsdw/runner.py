"""Headless simulation runner wrapping the C++20 _fsdw_core pybind11 engine."""

from __future__ import annotations

import datetime as dt
import hashlib
import json
import math
import platform
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, Callable

import yaml

from fsdw.ecu import DbcDatabase, EcuPlantLink, PlantState, encode_stack_command_frame
from fsdw.mcap_writer import McapWriter
from fsdw.metrics import evaluate_mcap_run
from fsdw.report import render_html_report

REPO_ROOT = Path(__file__).resolve().parents[2]


def _import_core() -> Any:
    """Locate and import the compiled _fsdw_core pybind11 module."""
    candidates = [
        REPO_ROOT / "core/build",
        REPO_ROOT / "build/core",
    ]
    for c in candidates:
        if c.exists() and str(c) not in sys.path:
            sys.path.insert(0, str(c))
    import _fsdw_core  # type: ignore[import-not-found]

    return _fsdw_core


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


def track_from_dict(core: Any, raw: dict[str, Any]) -> Any:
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

    obstacles = []
    for idx, o in enumerate(raw.get("obstacles", [])):
        obs = core.StaticObstacle()
        obs.id = int(o.get("id", idx))
        obs.name = str(o.get("name", f"obstacle_{idx}"))
        obs.kind = str(o.get("kind", "wall"))
        obs.x = float(o["x"])
        obs.y = float(o["y"])
        obs.z = float(o.get("z", 0.0))
        obs.yaw = float(o.get("yaw", 0.0))
        obs.length_x = float(o["length_x"])
        obs.width_y = float(o["width_y"])
        obs.height_z = float(o["height_z"])
        obs.reflectivity = float(o.get("reflectivity", 95.0))
        obs.collidable = bool(o.get("collidable", True))
        obstacles.append(obs)
    t.obstacles = obstacles
    return t


def load_track(core: Any, path: Path) -> tuple[Any, dict[str, Any]]:
    raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    return track_from_dict(core, raw), raw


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


def _extract_lidar_compact(
    points: Any,
    ground_stride: int = 4,
    obstacle_stride: int = 2,
    *,
    lidar_extrinsics: tuple[float, float, float, float, float, float] = (1.65, 0.0, 0.35, 0.0, 0.0, 0.0),
    vx: float = 0.0,
    vy: float = 0.0,
    yaw_rate: float = 0.0,
    scan_duration_s: float = 0.05,
) -> list[list[float]]:
    """Transform rolling-shutter LiDAR returns into deskewed end-of-scan ``base_link`` for MCAP/Rerun.

    Keeps all cone hits, dense static-obstacle/wall hits, and subsampled ground returns.
    """
    lx, ly, lz, lroll, lpitch, lyaw = lidar_extrinsics
    has_rot = abs(lroll) > 1e-9 or abs(lpitch) > 1e-9 or abs(lyaw) > 1e-9
    if has_rot:
        cr, sr = math.cos(lroll), math.sin(lroll)
        cp, sp = math.cos(lpitch), math.sin(lpitch)
        cy, sy = math.cos(lyaw), math.sin(lyaw)
        r00, r01, r02 = cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr
        r10, r11, r12 = sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr
        r20, r21, r22 = -sp, cp * sr, cp * cr

    def _to_base_end(pt: Any) -> tuple[float, float, float]:
        px, py, pz = float(pt.x), float(pt.y), float(pt.z)
        if has_rot:
            xb = r00 * px + r01 * py + r02 * pz + lx
            yb = r10 * px + r11 * py + r12 * pz + ly
            zb = r20 * px + r21 * py + r22 * pz + lz
        else:
            xb = px + lx
            yb = py + ly
            zb = pz + lz
        t_off = float(getattr(pt, "t", scan_duration_s))
        dt_rem = max(0.0, float(scan_duration_s) - t_off)
        if dt_rem > 1e-6 and (abs(vx) > 1e-6 or abs(vy) > 1e-6 or abs(yaw_rate) > 1e-6):
            dx = xb - float(vx) * dt_rem
            dy = yb - float(vy) * dt_rem
            dyaw = -float(yaw_rate) * dt_rem
            c = math.cos(dyaw)
            s = math.sin(dyaw)
            xb = dx * c - dy * s
            yb = dx * s + dy * c
        return xb, yb, zb

    out: list[list[float]] = []
    g_idx = 0
    o_idx = 0
    for pt in points:
        cid = int(pt.cone_id)
        if cid >= 0:
            xb, yb, zb = _to_base_end(pt)
            out.append([
                round(xb, 3),
                round(yb, 3),
                round(zb, 3),
                round(float(pt.intensity), 1),
                cid,
            ])
        elif cid == -2:
            if o_idx % obstacle_stride == 0:
                xb, yb, zb = _to_base_end(pt)
                out.append([
                    round(xb, 3),
                    round(yb, 3),
                    round(zb, 3),
                    round(float(pt.intensity), 1),
                    -2,
                ])
            o_idx += 1
        else:
            if g_idx % ground_stride == 0:
                xb, yb, zb = _to_base_end(pt)
                out.append([
                    round(xb, 3),
                    round(yb, 3),
                    round(zb, 3),
                    round(float(pt.intensity), 1),
                    -1,
                ])
            g_idx += 1
    return out


def _extract_local_plan(
    cl_pts: list[tuple[float, float]],
    closed_loop: bool,
    pose_x: float,
    pose_y: float,
    lookahead_m: float = 28.0,
) -> list[list[float]]:
    """Extract the upcoming lookahead slice of the centerline in world frame."""
    n = len(cl_pts)
    if n < 2:
        return []
    best_i = 0
    best_d2 = float("inf")
    for i, (cx, cy) in enumerate(cl_pts):
        d2 = (cx - pose_x) ** 2 + (cy - pose_y) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_i = i
    plan: list[list[float]] = [[round(cl_pts[best_i][0], 3), round(cl_pts[best_i][1], 3)]]
    acc = 0.0
    idx = best_i
    steps = 0
    while acc < lookahead_m and steps < n:
        nxt = (idx + 1) % n if closed_loop else idx + 1
        if nxt >= n:
            break
        dx = cl_pts[nxt][0] - cl_pts[idx][0]
        dy = cl_pts[nxt][1] - cl_pts[idx][1]
        acc += math.hypot(dx, dy)
        plan.append([round(cl_pts[nxt][0], 3), round(cl_pts[nxt][1], 3)])
        idx = nxt
        steps += 1
    return plan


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
    recording_profile: str | None = None,
    record_lidar: bool = False,
    live_rerun: str | None = None,
    live_pace_s: float = 0.0,
    stack_name: str | None = None,
    controller: Callable[[Any, Any], tuple[float, float]] | None = None,
    ecu_link: EcuPlantLink | None = None,
    ecu_dbc: DbcDatabase | None = None,
    venue: str = "hockenheim_fsg",
    difficulty: str = "easy",
    chalk_lines: bool = True,
    unrelated_ground_marks: bool = True,
) -> dict[str, Any]:
    from fsdw.envgen import build_race_environment

    core = _import_core()

    _base_track, base_track_raw = load_track(core, track_path)
    track_raw = build_race_environment(
        base_track_raw,
        venue=venue,
        difficulty=difficulty,
        seed=seed,
        chalk_lines=chalk_lines,
        unrelated_ground_marks=unrelated_ground_marks,
    )
    track = track_from_dict(core, track_raw)
    discipline = track_raw["discipline"]
    rules, rules_raw = load_rules(core, rules_path, discipline)
    vp, sensor_cfg, profile_raw = load_vehicle_profile(core, profile_path)

    effective_recording = recording_profile or str(profile_raw["recording_profile"])
    rich_recording = bool(record_lidar or effective_recording in ("debug_compressed", "dataset_full"))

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
    oc.drive_mode = (
        core.DriveMode.AUTONOMOUS
        if (controller is not None or ecu_link is not None)
        else core.DriveMode.AUTO_FOLLOW
    )
    oc.perception_mode = core.PerceptionMode.RAW
    oc.steering_delay_ms = float(profile_raw["actuation"]["steering_delay_ms"])
    oc.brake_delay_ms = float(profile_raw["actuation"]["brake_delay_ms"])
    oc.drive_delay_ms = float(profile_raw["actuation"].get("drive_delay_ms", 15.0))
    oc.seed = int(seed)
    oc.start_immediately = True
    for s in profile_raw.get("sensors", []):
        if s.get("type") == "lidar" and "extrinsics" in s:
            ex = s["extrinsics"]
            lp = core.Pose6Dof()
            lp.x = float(ex.get("x", oc.lidar.extrinsics.x))
            lp.y = float(ex.get("y", oc.lidar.extrinsics.y))
            lp.z = float(ex.get("z", oc.lidar.extrinsics.z))
            lp.roll = float(ex.get("roll", 0.0))
            lp.pitch = float(ex.get("pitch", 0.0))
            lp.yaw = float(ex.get("yaw", 0.0))
            oc.lidar.extrinsics = lp
            break
    lidar_ext_tuple = (
        float(oc.lidar.extrinsics.x),
        float(oc.lidar.extrinsics.y),
        float(oc.lidar.extrinsics.z),
        float(oc.lidar.extrinsics.roll),
        float(oc.lidar.extrinsics.pitch),
        float(oc.lidar.extrinsics.yaw),
    )

    orch = core.Orchestrator(track, rules, vp, sensor_cfg, af, oc)

    now_utc = dt.datetime.now(dt.timezone.utc)
    if run_id is None:
        run_id = f"r-{now_utc.strftime('%Y-%m-%d-%H%M%S')}"
    run_dir = output_dir / run_id
    run_dir.mkdir(parents=True, exist_ok=True)
    (run_dir / "track.yaml").write_text(yaml.safe_dump(track_raw, sort_keys=False), encoding="utf-8")
    mcap_path = run_dir / "run.mcap"
    metadata_path = run_dir / "metadata.json"
    report_path = run_dir / "report.html"

    # Persist custom/procedural track YAML next to the run so Rerun 3D always renders cones
    examples_dir = (REPO_ROOT / "spec/examples").resolve()
    try:
        in_examples = track_path.resolve().parent == examples_dir
    except Exception:
        in_examples = False
    if not in_examples:
        (run_dir / "track.yaml").write_text(track_path.read_text(encoding="utf-8"), encoding="utf-8")

    spec_version = (REPO_ROOT / "spec/VERSION").read_text(encoding="utf-8").strip()
    cl_pts = [(float(p["x"]), float(p["y"])) for p in track_raw.get("centerline", [])]

    live_logger = None
    if live_rerun:
        from fsdw.rerun_viewer import RerunRunLogger

        live_logger = RerunRunLogger(run_id=run_id, grpc_url=live_rerun, track_raw=track_raw)

    if controller is not None:
        reset_fn = getattr(controller, "reset", None)
        if callable(reset_fn):
            reset_fn(track_raw, rules_raw)

    if ecu_link is not None:
        ecu_link.reset()
        if ecu_dbc is None:
            ref_dbc = REPO_ROOT / "spec/examples/can/fsg_reference.dbc"
            if ref_dbc.exists():
                ecu_dbc = DbcDatabase.load(ref_dbc)

    trajectory: list[tuple[float, float, float]] = []
    all_laps: list[dict[str, Any]] = []
    all_events: list[dict[str, Any]] = []

    with McapWriter(mcap_path) as writer:
        writer.add_metadata(
            "fsdw.run",
            {
                "run_id": run_id,
                "spec_version": spec_version,
                "track": track.name,
                "discipline": discipline,
                "seed": str(seed),
            },
        )
        ch_gt_odom = writer.register_json_channel("/fsdw/ground_truth/odometry", "nav_msgs/Odometry")
        ch_cmd = writer.register_json_channel("/fsdw/control/command", "fsdw_msgs/ControlCommand")
        ch_wheels = writer.register_json_channel("/fsdw/vehicle/wheel_speeds", "fsdw_msgs/WheelSpeeds")
        ch_imu = writer.register_json_channel("/fsdw/sensors/imu_main/data", "sensor_msgs/Imu")
        ch_race = writer.register_json_channel("/fsdw/race/state", "fsdw_msgs/RaceState")
        ch_events = writer.register_json_channel("/fsdw/race/events", "fsdw_msgs/RaceEvent")
        ch_laps = writer.register_json_channel("/fsdw/race/laps", "fsdw_msgs/LapResult")
        ch_ecu = (
            writer.register_json_channel("/fsdw/ecu/state", "fsdw_msgs/EcuState")
            if ecu_link is not None
            else None
        )
        ch_lidar = ch_perc = ch_plan = ch_gt_cones = None
        if rich_recording:
            ch_lidar = writer.register_json_channel("/fsdw/sensors/lidar_main/points", "sensor_msgs/PointCloud2")
            ch_perc = writer.register_json_channel("/fsdw/perception/cones", "fsdw_msgs/ConeArray")
            ch_plan = writer.register_json_channel("/fsdw/planning/path", "nav_msgs/Path")
            ch_gt_cones = writer.register_json_channel("/fsdw/ground_truth/cones", "fsdw_msgs/ConeArray")

        max_steps = int(round(max_sim_time_s / oc.control_dt_s))
        last_step = None
        last_cones_hit = -1
        for seq in range(max_steps):
            ecu_act = None
            if ecu_link is not None:
                t_sim = float(orch.sim_time())
                stack_frames = None
                if controller is not None and ecu_dbc is not None:
                    steer_req, accel_req = controller(orch, last_step)
                    as_fin = bool(last_step is not None and last_step.race.status.name == "FINISHED")
                    stack_frames = [
                        encode_stack_command_frame(
                            ecu_dbc,
                            sim_time_s=t_sim,
                            steering_angle_rad=float(steer_req),
                            acceleration_m_s2=float(accel_req),
                            heartbeat=seq,
                            as_ready=True,
                            as_finished=as_fin,
                        )
                    ]
                if last_step is not None:
                    lgt = last_step.ground_truth
                    plant = PlantState(
                        sim_time_s=t_sim,
                        vx=float(lgt.vx),
                        vy=float(lgt.vy),
                        ax=float(last_step.imu.linear_acceleration.x),
                        ay=float(last_step.imu.linear_acceleration.y),
                        yaw_rate=float(lgt.yaw_rate),
                        steering_angle=float(lgt.wheels.steering_angle),
                        wheel_fl=float(lgt.wheels.fl_rad_s),
                        wheel_fr=float(lgt.wheels.fr_rad_s),
                        wheel_rl=float(lgt.wheels.rl_rad_s),
                        wheel_rr=float(lgt.wheels.rr_rad_s),
                        lap_counter=int(last_step.race.current_lap),
                        res_go=True,
                    )
                else:
                    plant = PlantState(sim_time_s=t_sim, res_go=True)
                ecu_act = ecu_link.step(plant, stack_can_frames=stack_frames)
                cmd = core.ControlCommand()
                cmd.stamp = t_sim
                cmd.longitudinal_mode = core.LongitudinalMode.ACCELERATION
                cmd.steering_angle = float(ecu_act.steering_angle_rad)
                cmd.acceleration = float(ecu_act.acceleration_m_s2)
                step_out = orch.step(cmd)
            elif controller is not None:
                steer, accel = controller(orch, last_step)
                cmd = core.ControlCommand()
                cmd.stamp = orch.sim_time()
                cmd.longitudinal_mode = core.LongitudinalMode.ACCELERATION
                cmd.steering_angle = float(steer)
                cmd.acceleration = float(accel)
                step_out = orch.step(cmd)
            else:
                step_out = orch.step()
            last_step = step_out
            t_ns = int(round(step_out.sim_time * 1e9))

            gt = step_out.ground_truth
            trajectory.append((gt.pose.x, gt.pose.y, gt.vx))

            odom_msg = {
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
            }
            cmd_msg = {
                "stamp": step_out.applied_command.stamp,
                "steering_angle": step_out.applied_command.steering_angle,
                "acceleration": step_out.applied_command.acceleration,
            }
            wheels_msg = {
                "fl": gt.wheels.fl_rad_s,
                "fr": gt.wheels.fr_rad_s,
                "rl": gt.wheels.rl_rad_s,
                "rr": gt.wheels.rr_rad_s,
                "steering_angle": gt.wheels.steering_angle,
            }
            imu_msg = {
                "ax": step_out.imu.linear_acceleration.x,
                "ay": step_out.imu.linear_acceleration.y,
                "az": step_out.imu.linear_acceleration.z,
                "gx": step_out.imu.angular_velocity.x,
                "gy": step_out.imu.angular_velocity.y,
                "gz": step_out.imu.angular_velocity.z,
            }
            race_msg = {
                "status": step_out.race.status.name,
                "as_state": step_out.race.as_state.name,
                "current_lap": step_out.race.current_lap,
                "elapsed_time": step_out.race.elapsed_time,
                "cones_hit": step_out.race.cones_hit,
                "off_course_count": step_out.race.off_course_count,
                "penalty_time": step_out.race.penalty_time,
                "progress": step_out.race.progress,
            }

            writer.write_json_message(ch_gt_odom, t_ns, odom_msg, sequence=seq)
            writer.write_json_message(ch_cmd, t_ns, cmd_msg, sequence=seq)
            writer.write_json_message(ch_wheels, t_ns, wheels_msg, sequence=seq)
            writer.write_json_message(ch_imu, t_ns, imu_msg, sequence=seq)
            writer.write_json_message(ch_race, t_ns, race_msg, sequence=seq)
            if ch_ecu is not None and ecu_act is not None:
                writer.write_json_message(ch_ecu, t_ns, ecu_act.to_dict(), sequence=seq)

            lidar_compact = None
            det_cones_list = None
            plan_pts = None
            if rich_recording or live_logger is not None:
                lidar_compact = _extract_lidar_compact(
                    orch.lidar_points(),
                    lidar_extrinsics=lidar_ext_tuple,
                    vx=float(gt.vx),
                    vy=float(gt.vy),
                    yaw_rate=float(gt.yaw_rate),
                    scan_duration_s=float(oc.control_dt_s),
                )
                det_cones_list = [
                    {
                        "id": int(c.id),
                        "x": round(float(c.x), 3),
                        "y": round(float(c.y), 3),
                        "z": round(float(c.z), 3),
                        "color": _color_to_str(core, c.color),
                        "confidence": round(float(c.confidence), 3),
                    }
                    for c in step_out.mock_cones
                ]
                plan_pts = _extract_local_plan(cl_pts, bool(track.closed_loop), gt.pose.x, gt.pose.y)

            if rich_recording and ch_lidar is not None and ch_perc is not None and ch_plan is not None and ch_gt_cones is not None:
                writer.write_json_message(
                    ch_lidar, t_ns, {"frame": "base_link", "pts": lidar_compact or []}, sequence=seq
                )
                writer.write_json_message(ch_perc, t_ns, {"cones": det_cones_list or []}, sequence=seq)
                writer.write_json_message(ch_plan, t_ns, {"points": plan_pts or []}, sequence=seq)
                if step_out.race.cones_hit != last_cones_hit:
                    last_cones_hit = int(step_out.race.cones_hit)
                    gt_cone_list = [
                        {
                            "id": int(c.id),
                            "x": round(float(c.x), 3),
                            "y": round(float(c.y), 3),
                            "color": _color_to_str(core, c.color),
                            "knocked_over": bool(c.knocked_over),
                        }
                        for c in orch.live_cones()
                    ]
                    writer.write_json_message(ch_gt_cones, t_ns, {"cones": gt_cone_list}, sequence=seq)

            if live_logger is not None:
                live_logger.set_time(step_out.sim_time)
                live_logger.log_odometry(odom_msg)
                live_logger.log_control(cmd_msg)
                live_logger.log_wheels(wheels_msg)
                live_logger.log_imu(imu_msg)
                live_logger.log_race_state(race_msg)
                if lidar_compact:
                    live_logger.log_lidar_points(lidar_compact)
                if det_cones_list is not None:
                    live_logger.log_perception_cones(det_cones_list, gt.pose.x, gt.pose.y, gt.pose.yaw)
                if plan_pts:
                    live_logger.log_planned_path(plan_pts)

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
                if live_logger is not None:
                    live_logger.set_time(ev.time)
                    live_logger.log_event(ev_dict)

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

            if live_logger is not None and live_pace_s > 0.0:
                time.sleep(live_pace_s)

            if orch.is_done():
                break

    if live_logger is not None:
        live_logger.flush()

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
        "drive_mode": "autonomous" if controller is not None else "auto_follow",
        "perception_mode": "raw",
        "ecu": profile_raw["ecu"]["mode"],
        "recording": effective_recording,
        "camera_transport": "none",
        "stack": {
            "name": stack_name or "fsdw-auto-follow",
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
            "lidar_raycaster": "fsdw-headless-raycaster",
            "carla": None,
        },
        "artifacts": {
            "mcap": str(mcap_path),
            "report": str(report_path),
            "mcap_sha256": mcap_sha256,
        },
    }
    metadata_path.write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")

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
