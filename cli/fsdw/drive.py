"""Interactive keyboard & scripted manual driving mode (`fsdw drive`).

Supports real-time WASD / Arrow-key driving at 20 Hz with:
  - Live 3D Rerun streaming (`--live-rerun`)
  - Optional CARLA 1.0 lockstep stereo rendering (`--carla`)
  - Full MCAP recording (`--out`) for instant replay in `fsdw ui`
  - Deterministic scripted inputs (`--script`) for automated cone-hit / wall / EBS tests
"""

from __future__ import annotations

import argparse
import base64
import datetime as dt
import hashlib
import json
import math
import platform
import select
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from fsdw.mcap_writer import McapWriter
from fsdw.metrics import evaluate_mcap_run
from fsdw.report import render_html_report
from fsdw.runner import (
    REPO_ROOT,
    _color_to_str,
    _extract_lidar_compact,
    _git_sha,
    _import_core,
    load_rules,
    load_track,
    load_vehicle_profile,
)


@dataclass
class ManualControlState:
    steering_rad: float = 0.0
    acceleration_m_s2: float = 0.0
    brake: float = 0.0
    ebs_triggered: bool = False
    quit_requested: bool = False
    reset_requested: bool = False


def parse_drive_script(spec: str) -> list[tuple[float, float, float, float, bool]]:
    """Parse ``t_start:t_end:steer_rad:accel_mps2[:ebs]`` comma-separated segments."""
    segments: list[tuple[float, float, float, float, bool]] = []
    if not spec.strip():
        return segments
    for part in spec.split(","):
        toks = [t.strip() for t in part.strip().split(":")]
        if len(toks) < 4:
            raise ValueError(f"Invalid drive script segment {part!r}; expected t0:t1:steer:accel[:ebs]")
        t0, t1 = float(toks[0]), float(toks[1])
        steer, accel = float(toks[2]), float(toks[3])
        ebs = (len(toks) >= 5 and toks[4].lower() in ("1", "true", "ebs"))
        segments.append((t0, t1, steer, accel, ebs))
    return segments


def eval_drive_script(
    segments: list[tuple[float, float, float, float, bool]], t_s: float
) -> ManualControlState:
    st = ManualControlState()
    for t0, t1, steer, accel, ebs in segments:
        if t0 <= t_s < t1:
            st.steering_rad = steer
            st.acceleration_m_s2 = accel
            st.brake = 1.0 if accel < -0.5 else 0.0
            st.ebs_triggered = ebs
            return st
    return st


def apply_key_to_state(state: ManualControlState, key: str, max_steer: float = 0.42) -> ManualControlState:
    """Update smooth keyboard control state from a single character/escape sequence."""
    k = key.lower()
    if k in ("q", "\x03"):  # q or Ctrl-C
        state.quit_requested = True
    elif k == "r":
        state.reset_requested = True
    elif k == " ":
        state.ebs_triggered = True
        state.acceleration_m_s2 = -12.0
        state.brake = 1.0
    elif k in ("w", "\x1b[a"):  # forward / Up
        state.acceleration_m_s2 = min(10.0, max(1.5, state.acceleration_m_s2 + 1.5))
        state.brake = 0.0
    elif k in ("s", "\x1b[b"):  # brake / Down
        state.acceleration_m_s2 = max(-12.0, min(-2.0, state.acceleration_m_s2 - 2.5))
        state.brake = min(1.0, state.brake + 0.35)
    elif k in ("a", "\x1b[d"):  # steer left (+rad)
        state.steering_rad = min(max_steer, state.steering_rad + 0.08)
    elif k in ("d", "\x1b[c"):  # steer right (-rad)
        state.steering_rad = max(-max_steer, state.steering_rad - 0.08)
    elif k == "x":  # center steering & coast
        state.steering_rad = 0.0
        state.acceleration_m_s2 = 0.0
        state.brake = 0.0
    return state


def decay_manual_state(state: ManualControlState) -> None:
    """Gentle self-centering and coast decay when no keys are pressed."""
    if not state.ebs_triggered:
        state.steering_rad *= 0.88
        if abs(state.steering_rad) < 0.01:
            state.steering_rad = 0.0
        if state.acceleration_m_s2 > 0.0:
            state.acceleration_m_s2 = max(0.0, state.acceleration_m_s2 - 0.5)
        elif state.acceleration_m_s2 < 0.0:
            state.acceleration_m_s2 = min(0.0, state.acceleration_m_s2 + 1.0)
        state.brake = max(0.0, state.brake - 0.2)


def _read_nonblocking_key() -> str | None:
    if not sys.stdin.isatty():
        return None
    rlist, _, _ = select.select([sys.stdin], [], [], 0.0)
    if not rlist:
        return None
    ch = sys.stdin.read(1)
    if ch == "\x1b":
        # Read possible arrow-key escape sequence (\x1b[A..D)
        r2, _, _ = select.select([sys.stdin], [], [], 0.005)
        if r2:
            ch += sys.stdin.read(2)
    return ch


def run_manual_drive(
    *,
    track_path: Path,
    rules_path: Path,
    profile_path: Path,
    out_dir: Path | None = None,
    dynamics_backend: str = "open-car-dynamics",
    seed: int = 7,
    max_time_s: float = 120.0,
    live_rerun: str | None = None,
    use_carla: bool = False,
    carla_host: str = "127.0.0.1",
    carla_port: int = 2000,
    weather: str = "ClearNoon",
    script: str | None = None,
    realtime: bool = True,
    venue: str = "hockenheim_fsg",
    difficulty: str = "easy",
    width: int = 640,
    height: int = 480,
) -> dict[str, Any]:
    """Run an interactive or scripted manual driving session."""
    import yaml
    from fsdw.envgen import build_race_environment
    from fsdw.runner import track_from_dict

    core = _import_core()
    _base_track, base_track_raw = load_track(core, track_path)
    track_raw = build_race_environment(
        base_track_raw,
        venue=venue,
        difficulty=difficulty,
        seed=seed,
    )
    track = track_from_dict(core, track_raw)
    rules, rules_raw = load_rules(core, rules_path, track_raw["discipline"])
    vp, sensor_cfg, profile_raw = load_vehicle_profile(core, profile_path)

    af = core.AutoFollowConfig()
    oc = core.OrchestratorConfig()
    oc.dynamics_backend = dynamics_backend
    oc.clock_mode = core.ClockMode.STEP_SYNCED
    oc.drive_mode = core.DriveMode.MANUAL
    oc.lidar.enabled = True
    oc.seed = int(seed)
    oc.start_immediately = True
    oc.steering_delay_ms = float(profile_raw["actuation"]["steering_delay_ms"])
    oc.brake_delay_ms = float(profile_raw["actuation"]["brake_delay_ms"])
    oc.drive_delay_ms = float(profile_raw["actuation"].get("drive_delay_ms", 15.0))
    for s in profile_raw.get("sensors", []):
        if s.get("type") == "lidar" and "extrinsics" in s:
            ex = s["extrinsics"]
            lp = core.Pose6Dof()
            lp.x, lp.y, lp.z = float(ex.get("x", 1.65)), float(ex.get("y", 0.0)), float(ex.get("z", 0.35))
            lp.roll, lp.pitch, lp.yaw = float(ex.get("roll", 0.0)), float(ex.get("pitch", 0.0)), float(ex.get("yaw", 0.0))
            oc.lidar.extrinsics = lp
            break
    lidar_ext = (
        float(oc.lidar.extrinsics.x), float(oc.lidar.extrinsics.y), float(oc.lidar.extrinsics.z),
        float(oc.lidar.extrinsics.roll), float(oc.lidar.extrinsics.pitch), float(oc.lidar.extrinsics.yaw),
    )

    orch = core.Orchestrator(track, rules, vp, sensor_cfg, af, oc)
    orch.reset(int(seed))

    segments = parse_drive_script(script) if script else []
    interactive = (script is None) and sys.stdin.isatty()
    ctrl = ManualControlState()

    bridge = None
    cam_names: list[str] = []
    if use_carla:
        from fsdw.carla_bridge import (
            CarlaBridgeConfig,
            CarlaLockstepBridge,
            carla_bgra_to_jpeg,
            fs_rollhoop_stereo_rig,
        )

        cams = fs_rollhoop_stereo_rig(width=width, height=height)
        cam_names = [c.name for c in cams]
        bridge = CarlaLockstepBridge(
            CarlaBridgeConfig(
                host=carla_host,
                port=carla_port,
                weather=weather,
                origin_z=0.5,
                fixed_delta_seconds=float(oc.control_dt_s),
                cameras=cams,
            )
        )
        bridge.setup_scene(track_raw)

    live_logger = None
    if live_rerun:
        from fsdw.rerun_viewer import RerunRunLogger

        live_logger = RerunRunLogger(
            run_id=out_dir.name if out_dir else "manual-drive",
            grpc_url=live_rerun,
            track_raw=track_raw,
            camera_names=cam_names or None,
        )

    mcap_path = None
    writer_obj = None
    if out_dir is not None:
        out_dir.mkdir(parents=True, exist_ok=True)
        (out_dir / "track.yaml").write_text(yaml.safe_dump(track_raw, sort_keys=False), encoding="utf-8")
        mcap_path = out_dir / "run.mcap"
        writer_obj = McapWriter(mcap_path)
        writer_obj.__enter__()
        ch_odom = writer_obj.register_json_channel("/fsdw/ground_truth/odometry", "fsdw/GroundTruthOdometry")
        ch_cmd = writer_obj.register_json_channel("/fsdw/control/command", "fsdw/ControlCommand")
        ch_wheels = writer_obj.register_json_channel("/fsdw/vehicle/wheel_speeds", "fsdw/WheelSpeeds")
        ch_imu = writer_obj.register_json_channel("/fsdw/sensors/imu_main/data", "fsdw/Imu")
        ch_race = writer_obj.register_json_channel("/fsdw/race/state", "fsdw/RaceState")
        ch_events = writer_obj.register_json_channel("/fsdw/race/events", "fsdw/RaceEvent")
        ch_lidar = writer_obj.register_json_channel("/fsdw/sensors/lidar_main/points", "fsdw/LidarPointsCompact")
        ch_cams = {
            cname: writer_obj.register_json_channel(
                f"/fsdw/sensors/{cname}/image_compressed", "fsdw/CompressedImage"
            )
            for cname in cam_names
        }

    old_tty = None
    if interactive:
        import termios
        import tty

        old_tty = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
        sys.stdout.write(
            "\r\nFSDW Manual Drive — W/S: accel/brake | A/D: steer | SPACE: EBS | X: coast | R: reset | Q: quit\r\n"
        )
        sys.stdout.flush()

    all_events: list[dict[str, Any]] = []
    trajectory: list[tuple[float, float, float]] = []
    steps = 0
    max_steps = int(round(max_time_s / float(oc.control_dt_s)))
    ebs_start_speed: float | None = None
    ebs_start_pos: tuple[float, float] | None = None
    ebs_stop_dist_m: float | None = None
    wheel_spins = [0.0, 0.0, 0.0, 0.0]
    dt_ctrl = float(oc.control_dt_s)

    try:
        for seq in range(max_steps):
            t_loop = time.perf_counter()
            if segments:
                ctrl = eval_drive_script(segments, orch.sim_time())
            else:
                got_key = False
                while True:
                    k = _read_nonblocking_key()
                    if k is None:
                        break
                    got_key = True
                    apply_key_to_state(ctrl, k, max_steer=float(vp.max_steering_angle_rad))
                if not got_key:
                    decay_manual_state(ctrl)

            if ctrl.quit_requested:
                break
            if ctrl.reset_requested:
                orch.reset(int(seed))
                ctrl = ManualControlState()
                continue

            cmd = core.ControlCommand()
            cmd.stamp = orch.sim_time()
            cmd.longitudinal_mode = core.LongitudinalMode.ACCELERATION
            cmd.steering_angle = float(ctrl.steering_rad)
            cmd.acceleration = float(-12.0 if ctrl.ebs_triggered else ctrl.acceleration_m_s2)
            cmd.brake = float(1.0 if ctrl.ebs_triggered else ctrl.brake)

            st = orch.step(cmd)
            gt = st.ground_truth
            steps += 1
            trajectory.append((gt.pose.x, gt.pose.y, gt.vx))

            if ctrl.ebs_triggered and ebs_start_pos is None:
                ebs_start_speed = float(gt.vx)
                ebs_start_pos = (float(gt.pose.x), float(gt.pose.y))
            if ebs_start_pos is not None and ebs_stop_dist_m is None and abs(float(gt.vx)) <= 0.15:
                ebs_stop_dist_m = math.hypot(gt.pose.x - ebs_start_pos[0], gt.pose.y - ebs_start_pos[1])

            frames = {}
            if bridge is not None:
                wheel_spins[0] = (wheel_spins[0] + float(gt.wheels.fl_rad_s) * dt_ctrl) % (2.0 * math.pi)
                wheel_spins[1] = (wheel_spins[1] + float(gt.wheels.fr_rad_s) * dt_ctrl) % (2.0 * math.pi)
                wheel_spins[2] = (wheel_spins[2] + float(gt.wheels.rl_rad_s) * dt_ctrl) % (2.0 * math.pi)
                wheel_spins[3] = (wheel_spins[3] + float(gt.wheels.rr_rad_s) * dt_ctrl) % (2.0 * math.pi)
                frames = bridge.step_pose(
                    gt.pose.x, gt.pose.y, gt.pose.z, gt.pose.roll, gt.pose.pitch, gt.pose.yaw,
                    steering_angle_rad=float(gt.wheels.steering_angle),
                    wheel_spins_rad=(wheel_spins[0], wheel_spins[1], wheel_spins[2], wheel_spins[3]),
                    live_cones=orch.live_cones(),
                )

            lidar_compact = _extract_lidar_compact(
                orch.lidar_points(),
                lidar_extrinsics=lidar_ext,
                vx=float(gt.vx),
                vy=float(gt.vy),
                yaw_rate=float(gt.yaw_rate),
                scan_duration_s=float(oc.control_dt_s),
            )
            t_ns = int(round(st.sim_time * 1e9))
            odom_msg = {
                "time": st.sim_time,
                "x": gt.pose.x, "y": gt.pose.y, "z": gt.pose.z,
                "roll": gt.pose.roll, "pitch": gt.pose.pitch, "yaw": gt.pose.yaw,
                "vx": gt.vx, "vy": gt.vy, "yaw_rate": gt.yaw_rate,
            }
            cmd_msg = {
                "stamp": st.applied_command.stamp,
                "steering_angle": st.applied_command.steering_angle,
                "acceleration": st.applied_command.acceleration,
            }
            wheels_msg = {
                "fl": gt.wheels.fl_rad_s, "fr": gt.wheels.fr_rad_s,
                "rl": gt.wheels.rl_rad_s, "rr": gt.wheels.rr_rad_s,
                "steering_angle": gt.wheels.steering_angle,
            }
            imu_msg = {
                "ax": st.imu.linear_acceleration.x, "ay": st.imu.linear_acceleration.y,
                "az": st.imu.linear_acceleration.z, "gx": st.imu.angular_velocity.x,
                "gy": st.imu.angular_velocity.y, "gz": st.imu.angular_velocity.z,
            }
            race_msg = {
                "status": st.race.status.name, "as_state": st.race.as_state.name,
                "current_lap": st.race.current_lap, "elapsed_time": st.race.elapsed_time,
                "cones_hit": st.race.cones_hit, "off_course_count": st.race.off_course_count,
                "penalty_time": st.race.penalty_time, "progress": st.race.progress,
            }

            if writer_obj is not None:
                writer_obj.write_json_message(ch_odom, t_ns, odom_msg, sequence=seq)
                writer_obj.write_json_message(ch_cmd, t_ns, cmd_msg, sequence=seq)
                writer_obj.write_json_message(ch_wheels, t_ns, wheels_msg, sequence=seq)
                writer_obj.write_json_message(ch_imu, t_ns, imu_msg, sequence=seq)
                writer_obj.write_json_message(ch_race, t_ns, race_msg, sequence=seq)
                writer_obj.write_json_message(
                    ch_lidar, t_ns, {"frame": "base_link", "pts": lidar_compact}, sequence=seq
                )

            if live_logger is not None:
                live_logger.set_time(st.sim_time)
                live_logger.log_odometry(odom_msg)
                live_logger.log_control(cmd_msg)
                live_logger.log_wheels(wheels_msg)
                live_logger.log_imu(imu_msg)
                live_logger.log_race_state(race_msg)
                live_logger.log_lidar_points(lidar_compact, frame="base_link")

            if frames:
                for cname, img in frames.items():
                    jpg = carla_bgra_to_jpeg(img.raw_data, img.width, img.height, quality=75)
                    if live_logger is not None:
                        live_logger.log_camera_jpeg(cname, jpg)
                    if writer_obj is not None and cname in ch_cams:
                        writer_obj.write_json_message(
                            ch_cams[cname], t_ns,
                            {
                                "format": "jpeg", "width": img.width, "height": img.height,
                                "data_b64": base64.b64encode(jpg).decode("ascii"),
                            },
                            sequence=seq,
                        )

            for ev in st.new_events:
                ev_d = {
                    "time": ev.time, "type": ev.type.name, "cone_id": ev.cone_id,
                    "penalty_seconds": ev.penalty_seconds, "x": ev.location.x,
                    "y": ev.location.y, "details": ev.details,
                }
                all_events.append(ev_d)
                if writer_obj is not None:
                    writer_obj.write_json_message(ch_events, int(round(ev.time * 1e9)), ev_d)
                if live_logger is not None:
                    live_logger.set_time(ev.time)
                    live_logger.log_event(ev_d)

            if interactive and seq % 2 == 0:
                sys.stdout.write(
                    f"\rt={st.sim_time:5.2f}s  vx={gt.vx:5.1f} m/s  steer={math.degrees(ctrl.steering_rad):+5.1f}deg  "
                    f"cones={st.race.cones_hit}  status={st.race.status.name:<10s}"
                )
                sys.stdout.flush()

            if orch.is_done() and not interactive:
                break
            if realtime and interactive:
                rem = float(oc.control_dt_s) - (time.perf_counter() - t_loop)
                if rem > 0.0:
                    time.sleep(rem)
    finally:
        if old_tty is not None:
            import termios

            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_tty)
            sys.stdout.write("\n")
        if live_logger is not None:
            live_logger.flush()
        if bridge is not None:
            bridge.close()
        if writer_obj is not None:
            writer_obj.__exit__(None, None, None)

    final_race = orch.race_summary()
    if out_dir is not None and mcap_path is not None and mcap_path.exists():
        now_utc = dt.datetime.now(dt.timezone.utc)
        cl_pts = [(float(p["x"]), float(p["y"])) for p in track_raw.get("centerline", [])]
        summary_dict = {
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
        report_path = out_dir / "report.html"
        metadata = {
            "run_id": out_dir.name,
            "spec_version": "0.1.0",
            "created_at": now_utc.strftime("%Y-%m-%dT%H:%M:%SZ"),
            "source": "sim",
            "loop": "sil",
            "clock": "step_synced",
            "ros_distro": profile_raw["ros_distro"],
            "drive_mode": "manual",
            "perception_mode": "raw",
            "ecu": profile_raw["ecu"]["mode"],
            "recording": "debug_compressed",
            "camera_transport": "jpeg_mcap" if cam_names else "none",
            "stack": {"name": "manual_driver", "git_sha": _git_sha()},
            "vehicle_profile": {
                "id": profile_raw["profile"],
                "version": int(profile_raw["version"]),
                "sha256": hashlib.sha256(profile_path.read_bytes()).hexdigest(),
            },
            "scenario": {
                "track": track.name,
                "discipline": track_raw["discipline"],
                "rules": f"{rules_raw['competition']}-{rules_raw['year']}",
                "weather": weather.lower(),
                "seed": int(seed),
                "faults": [],
            },
            "platform": {
                "arch": "arm64" if platform.machine().lower() in ("aarch64", "arm64") else "amd64",
                "cpu": platform.processor() or platform.machine(),
            },
            "simulator": {
                "version": "0.1.0",
                "dynamics": orch.dynamics_backend_name(),
                "lidar_raycaster": "fsdw-headless-raycaster",
                "carla": "1.0" if use_carla else None,
            },
            "artifacts": {
                "mcap": str(mcap_path),
                "report": str(report_path),
                "mcap_sha256": hashlib.sha256(mcap_path.read_bytes()).hexdigest(),
            },
        }
        (out_dir / "metadata.json").write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
        metrics = evaluate_mcap_run(mcap_path, centerline=cl_pts, closed_loop=bool(track.closed_loop))
        (out_dir / "metrics.json").write_text(json.dumps(metrics, indent=2) + "\n", encoding="utf-8")
        live_cones_meta = [
            {
                "id": c.id,
                "x": c.x,
                "y": c.y,
                "color": _color_to_str(core, c.color),
                "knocked_over": c.knocked_over,
            }
            for c in orch.live_cones()
        ]
        render_html_report(
            report_path, metadata, summary_dict, live_cones_meta, trajectory, [], all_events, metrics=metrics
        )

    return {
        "steps": steps,
        "sim_time_s": round(float(orch.sim_time()), 3),
        "final_status": final_race.status.name,
        "as_state": final_race.as_state.name,
        "cones_hit": int(final_race.cones_hit),
        "events": all_events,
        "ebs_start_speed_m_s": round(ebs_start_speed, 2) if ebs_start_speed is not None else None,
        "ebs_stop_distance_m": round(ebs_stop_dist_m, 2) if ebs_stop_dist_m is not None else None,
        "out_dir": str(out_dir) if out_dir else None,
    }


def register_cli(sub: argparse._SubParsersAction) -> None:  # type: ignore[type-arg]
    p = sub.add_parser("drive", help="Interactive keyboard or scripted manual driving mode")
    p.add_argument("--track", type=Path, default=REPO_ROOT / "spec/examples/track_trackdrive.yaml")
    p.add_argument("--rules", type=Path, default=REPO_ROOT / "spec/examples/rules_fsg_2026.yaml")
    p.add_argument("--profile", type=Path, default=REPO_ROOT / "spec/examples/vehicle_profile.yaml")
    p.add_argument("--out", type=Path, default=None, help="Optional run directory to record MCAP + report")
    p.add_argument("--dynamics", default="open-car-dynamics")
    p.add_argument("--seed", type=int, default=7)
    p.add_argument("--max-time", type=float, default=120.0)
    p.add_argument(
        "--live-rerun",
        nargs="?",
        const="rerun+http://127.0.0.1:9876/proxy",
        default=None,
        help="Stream live 3D vehicle + LiDAR (+ cameras) to Rerun gRPC proxy",
    )
    p.add_argument("--carla", action="store_true", help="Attach live CARLA 1.0 lockstep stereo cameras")
    p.add_argument("--carla-host", default="127.0.0.1")
    p.add_argument("--carla-port", type=int, default=2000)
    p.add_argument("--weather", default="ClearNoon")
    p.add_argument("--venue", default="hockenheim_fsg", choices=["hockenheim_fsg", "clean"])
    p.add_argument("--difficulty", default="easy", choices=["easy", "hard"])
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--script", type=str, default=None, help="Scripted input t0:t1:steer:accel[:ebs],...")
    p.set_defaults(func=_cmd_drive)


def _cmd_drive(args: argparse.Namespace) -> int:
    res = run_manual_drive(
        track_path=args.track.resolve(),
        rules_path=args.rules.resolve(),
        profile_path=args.profile.resolve(),
        out_dir=args.out.resolve() if args.out else None,
        dynamics_backend=args.dynamics,
        seed=args.seed,
        max_time_s=args.max_time,
        live_rerun=args.live_rerun,
        use_carla=args.carla,
        carla_host=args.carla_host,
        carla_port=args.carla_port,
        weather=args.weather,
        script=args.script,
        venue=args.venue,
        difficulty=args.difficulty,
        width=args.width,
        height=args.height,
    )
    print(json.dumps(res, indent=2))
    return 0
