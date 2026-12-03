"""Rerun 3D visualization exporter and self-hosted web viewer helper (`fsw view` / `fsw ui`).

Exports any FS Workbench run directory (`run.mcap` + `metadata.json`) to a Rerun `.rrd`
recording with:
  - Exact FSG-sized 3D colored cones (blue, yellow, small/large orange) & centerline
  - 6-DOF vehicle chassis transform & growing trajectory strip
  - Synchronized telemetry plots (speed, steering, accel, yaw rate, IMU, wheel speeds)
  - Discrete race & penalty events as TextLog
  - Default multi-panel Rerun Blueprint (3D view + telemetry time-series + events)
"""

from __future__ import annotations

import json
import math
import os
import shutil
import subprocess
from pathlib import Path
from typing import Any

import yaml

from fsw.mcap_reader import McapReader
from fsw.runner import REPO_ROOT


def _euler_to_quat_xyzw(roll: float, pitch: float, yaw: float) -> list[float]:
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return [
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ]


def _find_track_yaml(track_name: str) -> dict[str, Any] | None:
    examples_dir = REPO_ROOT / "spec/examples"
    if not examples_dir.exists():
        return None
    for p in examples_dir.glob("track_*.yaml"):
        try:
            raw = yaml.safe_load(p.read_text(encoding="utf-8"))
            if raw.get("name") == track_name:
                return raw
        except Exception:
            continue
    return None


def export_run_to_rrd(run_dir: Path, out_rrd: Path | None = None) -> Path:
    """Convert a recorded FS Workbench run directory into a rich 3D Rerun `.rrd` file."""
    import rerun as rr
    import rerun.blueprint as rrb

    run_dir = Path(run_dir).resolve()
    mcap_path = run_dir / "run.mcap"
    meta_path = run_dir / "metadata.json"
    if not mcap_path.exists():
        raise FileNotFoundError(f"Missing MCAP file: {mcap_path}")

    meta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.exists() else {}
    run_id = str(meta.get("run_id", run_dir.name))
    track_name = str(meta.get("scenario", {}).get("track", ""))
    rrd_path = Path(out_rrd) if out_rrd is not None else (run_dir / "run.rrd")

    reader = McapReader(mcap_path)
    by_topic = reader.read_by_topic(log_time_order=True)

    rec = rr.RecordingStream(application_id="fs_workbench", recording_id=run_id)
    rec.save(str(rrd_path))

    # Default multi-panel blueprint: 3D Track on left, Telemetry + Events on right
    blueprint = rrb.Blueprint(
        rrb.Horizontal(
            rrb.Spatial3DView(name="3D Track & Vehicle", origin="/world"),
            rrb.Vertical(
                rrb.TimeSeriesView(name="Speed & Accel", origin="/telemetry/motion"),
                rrb.TimeSeriesView(name="Steering & Yaw Rate", origin="/telemetry/lateral"),
                rrb.TextLogView(name="Race Events", origin="/race/events"),
                row_shares=[2, 2, 1],
            ),
            column_shares=[3, 2],
        ),
        collapse_panels=True,
    )
    rec.send_blueprint(blueprint)

    # Coordinate frame: REP-103 Right-Handed Z-up
    rec.log("world", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)

    # Static track geometry (cones & centerline)
    track_raw = _find_track_yaml(track_name)
    if track_raw:
        by_color: dict[str, list[tuple[float, float]]] = {
            "blue": [],
            "yellow": [],
            "orange_small": [],
            "orange_large": [],
        }
        for c in track_raw.get("cones", []):
            col = str(c.get("color", "blue"))
            by_color.setdefault(col, []).append((float(c["x"]), float(c["y"])))

        color_styles = {
            "blue": ([37, 99, 235], [0.114, 0.114, 0.1625]),
            "yellow": ([234, 179, 8], [0.114, 0.114, 0.1625]),
            "orange_small": ([249, 115, 22], [0.114, 0.114, 0.1625]),
            "orange_large": ([220, 38, 38], [0.1425, 0.1425, 0.2525]),
        }
        for col, pts in by_color.items():
            if not pts:
                continue
            rgb, half = color_styles.get(col, ([180, 180, 180], [0.114, 0.114, 0.1625]))
            centers = [[x, y, half[2]] for x, y in pts]
            half_sizes = [half for _ in pts]
            rec.log(
                f"world/track/cones/{col}",
                rr.Boxes3D(
                    centers=centers,
                    half_sizes=half_sizes,
                    colors=[rgb] * len(pts),
                    fill_mode="solid",
                ),
                static=True,
            )

        cl = track_raw.get("centerline", [])
        if len(cl) >= 2:
            strip = [[float(p["x"]), float(p["y"]), 0.02] for p in cl]
            if track_raw.get("closed_loop"):
                strip.append(strip[0])
            rec.log(
                "world/track/centerline",
                rr.LineStrips3D([strip], colors=[[100, 116, 139]], radii=[0.04]),
                static=True,
            )

    # Static Formula Student car chassis box in vehicle base_link frame (rear axle at origin)
    rec.log(
        "world/vehicle/chassis",
        rr.Boxes3D(
            centers=[[0.90, 0.0, 0.42]],
            half_sizes=[[1.45, 0.70, 0.35]],
            colors=[[56, 189, 248]],
            fill_mode="solid",
            labels=[run_id],
        ),
        static=True,
    )

    # Log ground-truth 6-DOF pose, growing trajectory, and speed/yaw-rate scalars
    traj_pts: list[list[float]] = []
    for t_ns, p in by_topic.get("/fsw/ground_truth/odometry", []):
        t_s = float(p.get("time", t_ns * 1e-9))
        rec.set_time("sim_time", duration=t_s)
        x, y, z = float(p["x"]), float(p["y"]), float(p.get("z", 0.0))
        roll = float(p.get("roll", 0.0))
        pitch = float(p.get("pitch", 0.0))
        yaw = float(p.get("yaw", 0.0))

        rec.log(
            "world/vehicle",
            rr.Transform3D(
                translation=[x, y, z],
                quaternion=rr.Quaternion(xyzw=_euler_to_quat_xyzw(roll, pitch, yaw)),
            ),
        )
        traj_pts.append([x, y, z + 0.08])
        if len(traj_pts) >= 2:
            rec.log(
                "world/trajectory",
                rr.LineStrips3D([traj_pts], colors=[[56, 189, 248]], radii=[0.08]),
            )

        rec.log("telemetry/motion/speed_mps", rr.Scalars(float(p.get("vx", 0.0))))
        rec.log("telemetry/lateral/yaw_rate_rads", rr.Scalars(float(p.get("yaw_rate", 0.0))))

    for t_ns, p in by_topic.get("/fsw/control/command", []):
        rec.set_time("sim_time", duration=t_ns * 1e-9)
        rec.log("telemetry/lateral/steering_rad", rr.Scalars(float(p.get("steering_angle", 0.0))))
        rec.log("telemetry/motion/accel_cmd_mps2", rr.Scalars(float(p.get("acceleration", 0.0))))

    for t_ns, p in by_topic.get("/fsw/sensors/imu_main/data", []):
        rec.set_time("sim_time", duration=t_ns * 1e-9)
        rec.log("telemetry/imu/ax", rr.Scalars(float(p.get("ax", 0.0))))
        rec.log("telemetry/imu/ay", rr.Scalars(float(p.get("ay", 0.0))))

    for t_ns, p in by_topic.get("/fsw/race/state", []):
        rec.set_time("sim_time", duration=t_ns * 1e-9)
        rec.log("race/progress", rr.Scalars(float(p.get("progress", 0.0))))
        rec.log("race/cones_hit", rr.Scalars(float(p.get("cones_hit", 0))))

    for t_ns, ev in by_topic.get("/fsw/race/events", []):
        rec.set_time("sim_time", duration=float(ev.get("time", t_ns * 1e-9)))
        ev_type = str(ev.get("type", "EVENT"))
        details = str(ev.get("details", ""))
        pen = float(ev.get("penalty_seconds", 0.0))
        level = rr.TextLogLevel.WARN if ev_type in ("CONE_HIT", "OFF_COURSE", "DNF", "EMERGENCY") else rr.TextLogLevel.INFO
        msg = f"{ev_type}: {details}" + (f" (+{pen:.2f}s)" if pen > 0 else "")
        rec.log("race/events", rr.TextLog(msg, level=level))

    rec.flush()
    return rrd_path


def start_rerun_web_viewer(bind: str = "0.0.0.0", port: int = 9090) -> subprocess.Popen[bytes] | None:
    """Start Rerun's self-hosted Rust/WASM web viewer over HTTP if `rerun` CLI is installed."""
    rerun_bin = shutil.which("rerun")
    if not rerun_bin:
        return None
    env = os.environ.copy()
    env["RERUN_ANALYTICS"] = "0"
    return subprocess.Popen(
        [rerun_bin, "--serve-web", "--bind", bind, "--web-viewer-port", str(port)],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        env=env,
    )
