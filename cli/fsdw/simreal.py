"""Phase 3 Sim-vs-Real comparison pipeline (`fsdw simreal`).

Builds a digital twin track from either a known track layout YAML or a vehicle
run's SLAM cone map (`/fsdw/mapping/cones`), runs closed-loop twin simulation and
open-loop dynamics replay, and computes stack-level deltas, trajectory lateral
deviation, speed-profile RMSE, and two-sample KS / 1-Wasserstein distribution
shift statistics into `simreal.json`.

CLI integration (auto-registered via `fsdw.cli._register_plugins`):
  - `fsdw simreal compare <vehicle_run> --out <dir> [--track <layout.yaml>]`
  - `fsdw simreal demo --out <dir> [--track spec/examples/track_trackdrive.yaml]`
"""

from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import math
import random
from pathlib import Path
from typing import Any

import yaml

from fsdw.audit import audit_mcap
from fsdw.mcap_reader import McapReader
from fsdw.mcap_writer import McapWriter
from fsdw.metrics import evaluate_mcap_run
from fsdw.report import render_html_report
from fsdw.runner import REPO_ROOT, _git_sha, run_simulation
from fsdw.sysid import open_loop_dynamics_check
from fsdw.trackgen import write_track_yaml


# ---------------------------------------------------------------------------
# Pure-Python statistical utilities (zero SciPy dependency)
# ---------------------------------------------------------------------------


def _mean_std(vals: list[float]) -> tuple[float, float]:
    if not vals:
        return 0.0, 0.0
    n = len(vals)
    mean = sum(vals) / n
    var = sum((v - mean) ** 2 for v in vals) / n
    return mean, math.sqrt(max(0.0, var))


def ks_statistic(a: list[float], b: list[float]) -> float:
    """Exact two-sample Kolmogorov-Smirnov statistic sup_x |F_a(x) - F_b(x)|."""
    if not a or not b:
        return 0.0
    sa = sorted(float(x) for x in a)
    sb = sorted(float(x) for x in b)
    na, nb = len(sa), len(sb)
    ia = ib = 0
    max_diff = 0.0
    while ia < na or ib < nb:
        if ia < na and (ib >= nb or sa[ia] < sb[ib]):
            val = sa[ia]
        elif ib < nb and (ia >= na or sb[ib] < sa[ia]):
            val = sb[ib]
        else:
            val = sa[ia]
        while ia < na and sa[ia] <= val:
            ia += 1
        while ib < nb and sb[ib] <= val:
            ib += 1
        diff = abs(ia / na - ib / nb)
        if diff > max_diff:
            max_diff = diff
    return max_diff


def wasserstein_1(a: list[float], b: list[float]) -> float:
    """Exact 1-Wasserstein (Earth Mover's) distance between two 1D empirical samples."""
    if not a or not b:
        return 0.0
    sa = sorted(float(x) for x in a)
    sb = sorted(float(x) for x in b)
    all_vals = sorted(set(sa) | set(sb))
    if len(all_vals) < 2:
        return 0.0
    na, nb = len(sa), len(sb)
    ia = ib = 0
    dist = 0.0
    for k in range(len(all_vals) - 1):
        x0 = all_vals[k]
        x1 = all_vals[k + 1]
        while ia < na and sa[ia] <= x0:
            ia += 1
        while ib < nb and sb[ib] <= x0:
            ib += 1
        dist += abs(ia / na - ib / nb) * (x1 - x0)
    return dist


def _signal_shift(real_vals: list[float], sim_vals: list[float]) -> dict[str, float]:
    rm, rs = _mean_std(real_vals)
    sm, ss = _mean_std(sim_vals)
    return {
        "real_mean": round(rm, 5),
        "real_std": round(rs, 5),
        "sim_mean": round(sm, 5),
        "sim_std": round(ss, 5),
        "ks_statistic": round(ks_statistic(real_vals, sim_vals), 5),
        "wasserstein_1": round(wasserstein_1(real_vals, sim_vals), 5),
    }


# ---------------------------------------------------------------------------
# Geometry helpers for trajectory comparison and twin construction
# ---------------------------------------------------------------------------


def _point_to_polyline_dist(px: float, py: float, poly: list[tuple[float, float]]) -> float:
    if not poly:
        return 0.0
    if len(poly) == 1:
        return math.hypot(px - poly[0][0], py - poly[0][1])
    best_d2 = float("inf")
    for i in range(len(poly) - 1):
        ax, ay = poly[i]
        bx, by = poly[i + 1]
        abx, aby = bx - ax, by - ay
        l2 = abx * abx + aby * aby
        if l2 < 1e-12:
            d2 = (px - ax) ** 2 + (py - ay) ** 2
        else:
            u = max(0.0, min(1.0, ((px - ax) * abx + (py - ay) * aby) / l2))
            cx, cy = ax + u * abx, ay + u * aby
            d2 = (px - cx) ** 2 + (py - cy) ** 2
        if d2 < best_d2:
            best_d2 = d2
    return math.sqrt(best_d2)


def _resample_speed_profile(
    traj: list[tuple[float, float, float]], n_samples: int = 200
) -> list[float]:
    """Resample speed vx along normalized arc length u in [0, 1]."""
    if not traj:
        return []
    if len(traj) == 1:
        return [traj[0][2]] * n_samples
    s = [0.0]
    for i in range(1, len(traj)):
        s.append(s[-1] + math.hypot(traj[i][0] - traj[i - 1][0], traj[i][1] - traj[i - 1][1]))
    total = s[-1]
    if total < 1e-6:
        return [traj[0][2]] * n_samples
    out: list[float] = []
    j = 0
    for k in range(n_samples):
        target = total * k / max(1, n_samples - 1)
        while j + 1 < len(s) - 1 and s[j + 1] < target:
            j += 1
        seg = max(1e-9, s[j + 1] - s[j])
        frac = max(0.0, min(1.0, (target - s[j]) / seg))
        v = traj[j][2] + frac * (traj[j + 1][2] - traj[j][2])
        out.append(v)
    return out


def _downsample_centerline(pts: list[tuple[float, float]], spacing_m: float = 1.5) -> list[tuple[float, float]]:
    if len(pts) < 2:
        return pts
    out = [pts[0]]
    acc = 0.0
    for i in range(1, len(pts)):
        d = math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
        acc += d
        if acc >= spacing_m:
            out.append(pts[i])
            acc = 0.0
    return out


# ---------------------------------------------------------------------------
# Twin track builders
# ---------------------------------------------------------------------------


def twin_from_layout(
    layout_path: Path, output_path: Path | None = None
) -> tuple[dict[str, Any], list[str]]:
    """Build a digital twin track directly from a known ground-truth layout YAML."""
    track = yaml.safe_load(Path(layout_path).read_text(encoding="utf-8"))
    if output_path is not None:
        write_track_yaml(track, output_path)
    return track, []


def twin_from_slam_map(
    mcap_path: Path,
    *,
    discipline: str = "autocross",
    track_name: str = "slam-twin-track",
    output_path: Path | None = None,
) -> tuple[dict[str, Any], list[str]]:
    """Build a digital twin track from a vehicle MCAP's `/fsdw/mapping/cones` + odometry.

    Flags circularity because evaluating perception or mapping against a twin
    built from the stack's own SLAM cone map cannot measure absolute map error.
    """
    reader = McapReader(Path(mcap_path))
    by_topic = reader.read_by_topic()

    map_msgs = by_topic.get("/fsdw/mapping/cones", [])
    if not map_msgs:
        raise ValueError(
            f"Cannot build SLAM twin track: {mcap_path} has no /fsdw/mapping/cones messages"
        )

    # Use the final (most converged) SLAM cone map snapshot
    raw_cones = map_msgs[-1][1].get("cones", [])
    if len(raw_cones) < 4:
        raise ValueError(f"SLAM map has too few cones ({len(raw_cones)} < 4)")

    valid_colors = {"blue", "yellow", "orange_small", "orange_large"}
    cones: list[dict[str, Any]] = []
    seen_xy: list[tuple[float, float]] = []
    cid = 0
    for c in raw_cones:
        cx, cy = float(c["x"]), float(c["y"])
        # Deduplicate cones closer than 0.6 m
        if any(math.hypot(cx - sx, cy - sy) < 0.6 for sx, sy in seen_xy):
            continue
        seen_xy.append((cx, cy))
        col = str(c.get("color", "blue"))
        if col not in valid_colors:
            col = "blue"
        cones.append(
            {
                "id": cid,
                "x": round(cx, 3),
                "y": round(cy, 3),
                "z": round(float(c.get("z", 0.0)), 3),
                "color": col,
            }
        )
        cid += 1

    odom_msgs = by_topic.get("/fsdw/estimation/odometry", []) or by_topic.get(
        "/fsdw/ground_truth/odometry", []
    )
    if len(odom_msgs) < 5:
        raise ValueError("SLAM twin requires at least 5 odometry samples to reconstruct centerline")

    raw_xy = [(float(m["x"]), float(m["y"])) for _, m in odom_msgs]
    # Keep first lap if vehicle returned near start after > 80 m of travel
    cl_raw: list[tuple[float, float]] = [raw_xy[0]]
    travel = 0.0
    closed_loop = False
    for p in raw_xy[1:]:
        step = math.hypot(p[0] - cl_raw[-1][0], p[1] - cl_raw[-1][1])
        travel += step
        cl_raw.append(p)
        if travel > 80.0 and math.hypot(p[0] - raw_xy[0][0], p[1] - raw_xy[0][1]) < 3.5:
            closed_loop = True
            break

    centerline = _downsample_centerline(cl_raw, spacing_m=1.5)
    if len(centerline) < 4:
        centerline = raw_xy[: max(4, len(raw_xy))]

    # Start pose from initial vehicle odometry; place start/finish line ~6 m ahead
    o0 = odom_msgs[0][1]
    sx, sy = float(o0["x"]), float(o0["y"])
    syaw = float(o0.get("yaw", math.atan2(centerline[1][1] - centerline[0][1], centerline[1][0] - centerline[0][0])))

    # Locate centerline point ~6 m ahead of start_pose for start/finish gate
    gate_idx = 0
    acc = 0.0
    for i in range(1, len(centerline)):
        acc += math.hypot(centerline[i][0] - centerline[i - 1][0], centerline[i][1] - centerline[i - 1][1])
        if acc >= 6.0:
            gate_idx = i
            break
    gx, gy = centerline[gate_idx]
    gnx = centerline[min(gate_idx + 1, len(centerline) - 1)][0] - centerline[max(gate_idx - 1, 0)][0]
    gny = centerline[min(gate_idx + 1, len(centerline) - 1)][1] - centerline[max(gate_idx - 1, 0)][1]
    glen = max(1e-6, math.hypot(gnx, gny))
    nx, ny = -gny / glen, gnx / glen

    # Reorder centerline so index 0 is near the start/finish gate on closed loops
    if closed_loop and gate_idx > 0:
        centerline = centerline[gate_idx:] + centerline[:gate_idx]

    safe_name = track_name.lower().replace(" ", "-")
    track: dict[str, Any] = {
        "spec_version": "0.1.0",
        "name": safe_name,
        "discipline": discipline,
        "source": "slam_map",
        "closed_loop": closed_loop,
        "surface": {
            "material": "asphalt",
            "friction_mu": 1.2,
            "roughness_iso_class": "B",
            "painted_limit_lines": True,
        },
        "start_pose": {"x": round(sx, 3), "y": round(sy, 3), "yaw": round(syaw, 4)},
        "timing_lines": [
            {
                "name": "start_finish",
                "role": "start_finish",
                "p1": {"x": round(gx - 2.5 * nx, 3), "y": round(gy - 2.5 * ny, 3)},
                "p2": {"x": round(gx + 2.5 * nx, 3), "y": round(gy + 2.5 * ny, 3)},
            }
        ],
        "centerline": [{"x": round(p[0], 3), "y": round(p[1], 3)} for p in centerline],
        "cones": cones,
    }

    circular_flags = [
        "slam_map_twin: perception and mapping metrics are circular because the twin track was reconstructed from the car's own /fsdw/mapping/cones map"
    ]
    if output_path is not None:
        write_track_yaml(track, output_path)
    return track, circular_flags


# ---------------------------------------------------------------------------
# Run comparison
# ---------------------------------------------------------------------------


def _load_run_metadata(run_dir: Path) -> dict[str, Any]:
    for fname in ("metadata.json", "run_metadata.json"):
        p = run_dir / fname
        if p.exists():
            return json.loads(p.read_text(encoding="utf-8"))
    return {}


def _load_json_if_exists(path: Path) -> dict[str, Any]:
    if path.exists():
        return json.loads(path.read_text(encoding="utf-8"))
    return {}


def _extract_run_signals(mcap_path: Path) -> dict[str, Any]:
    reader = McapReader(mcap_path)
    by_topic = reader.read_by_topic()
    odom_msgs = by_topic.get("/fsdw/estimation/odometry", []) or by_topic.get(
        "/fsdw/ground_truth/odometry", []
    )
    cmd_msgs = by_topic.get("/fsdw/control/command", [])
    imu_msgs = by_topic.get("/fsdw/sensors/imu_main/data", [])
    race_msgs = by_topic.get("/fsdw/race/state", [])
    lap_msgs = by_topic.get("/fsdw/race/laps", [])

    traj = [
        (float(m["x"]), float(m["y"]), float(m.get("vx", 0.0)))
        for _, m in odom_msgs
        if "x" in m and "y" in m
    ]
    vx = [float(m.get("vx", 0.0)) for _, m in odom_msgs]
    yaw_rate = [float(m.get("yaw_rate", 0.0)) for _, m in odom_msgs]
    if not yaw_rate and imu_msgs:
        yaw_rate = [float(m.get("gz", 0.0)) for _, m in imu_msgs]
    steering = [float(m.get("steering_angle", 0.0)) for _, m in cmd_msgs]
    accel = [float(m.get("acceleration", 0.0)) for _, m in cmd_msgs]
    imu_ay = [float(m.get("ay", 0.0)) for _, m in imu_msgs]

    return {
        "trajectory": traj,
        "signals": {
            "vx_m_s": vx,
            "yaw_rate_rad_s": yaw_rate,
            "steering_angle_rad": steering,
            "acceleration_m_s2": accel,
            "imu_ay_m_s2": imu_ay,
        },
        "last_race": race_msgs[-1][1] if race_msgs else {},
        "laps": [m for _, m in lap_msgs],
    }


def _extract_stack_metrics(run_dir: Path, extracted: dict[str, Any]) -> dict[str, float | int | None]:
    meta = _load_run_metadata(run_dir)
    metrics = _load_json_if_exists(run_dir / "metrics.json")
    summary = meta.get("summary") or {}
    last_race = extracted.get("last_race") or {}

    elapsed = summary.get("elapsed_time", last_race.get("elapsed_time", 0.0))
    penalty = summary.get("penalty_time", last_race.get("penalty_time", 0.0))
    corrected = summary.get("corrected_time", float(elapsed or 0.0) + float(penalty or 0.0))
    cones_hit = summary.get("cones_hit", last_race.get("cones_hit", 0))
    off_course = summary.get("off_course_count", last_race.get("off_course_count", 0))

    best_lap: float | None = None
    lap_times = [
        float(l["lap_time"])
        for l in extracted.get("laps", [])
        if l.get("valid", True) and l.get("lap_time") is not None
    ]
    if lap_times:
        best_lap = min(lap_times)
    elif isinstance(metrics.get("race"), dict) and metrics["race"].get("best_lap_s") is not None:
        best_lap = float(metrics["race"]["best_lap_s"])

    return {
        "elapsed_time_s": round(float(elapsed or 0.0), 4),
        "corrected_time_s": round(float(corrected or 0.0), 4),
        "best_lap_s": round(best_lap, 4) if best_lap is not None else None,
        "cones_hit": int(cones_hit or 0),
        "off_course": int(off_course or 0),
    }


def _delta_pair(real_val: float | int | None, sim_val: float | int | None) -> dict[str, Any]:
    if real_val is None or sim_val is None:
        return {"real": real_val, "sim": sim_val, "delta": None}
    diff = real_val - sim_val
    if isinstance(diff, float):
        diff = round(diff, 4)
    return {"real": real_val, "sim": sim_val, "delta": diff}


def _meta_track_and_discipline(meta: dict[str, Any]) -> tuple[str | None, str | None]:
    scen = meta.get("scenario") if isinstance(meta.get("scenario"), dict) else {}
    track = scen.get("track") or meta.get("track")
    disc = scen.get("discipline") or meta.get("discipline")
    return (str(track) if track else None, str(disc) if disc else None)


def compare_runs(
    real_run_dir: Path,
    sim_run_dir: Path,
    *,
    twin_source: str = "layout",
    circular_flags: list[str] | None = None,
    replay_result: dict[str, Any] | None = None,
    replay_run_id: str | None = None,
) -> dict[str, Any]:
    """Compare a real/vehicle run directory against its simulation twin run directory."""
    real_dir = Path(real_run_dir)
    sim_dir = Path(sim_run_dir)
    real_meta = _load_run_metadata(real_dir)
    sim_meta = _load_run_metadata(sim_dir)

    real_ext = _extract_run_signals(real_dir / "run.mcap")
    sim_ext = _extract_run_signals(sim_dir / "run.mcap")

    real_m = _extract_stack_metrics(real_dir, real_ext)
    sim_m = _extract_stack_metrics(sim_dir, sim_ext)

    stack_level = {
        k: _delta_pair(real_m[k], sim_m[k])
        for k in ("elapsed_time_s", "corrected_time_s", "best_lap_s", "cones_hit", "off_course")
    }

    # Trajectory lateral deviation & arc-length resampled speed profile RMSE
    real_traj = real_ext["trajectory"]
    sim_traj = sim_ext["trajectory"]
    sim_xy = [(x, y) for x, y, _ in sim_traj]
    if real_traj and sim_xy:
        # Subsample real trajectory if huge so pure-Python distance stays fast
        stride = max(1, len(real_traj) // 400)
        devs = [_point_to_polyline_dist(x, y, sim_xy) for x, y, _ in real_traj[::stride]]
        mean_lat = sum(devs) / len(devs)
        max_lat = max(devs)
    else:
        mean_lat = 0.0
        max_lat = 0.0

    real_vp = _resample_speed_profile(real_traj, n_samples=200)
    sim_vp = _resample_speed_profile(sim_traj, n_samples=200)
    if real_vp and sim_vp:
        speed_rmse = math.sqrt(sum((a - b) ** 2 for a, b in zip(real_vp, sim_vp)) / len(real_vp))
    else:
        speed_rmse = 0.0

    shift_stats: dict[str, dict[str, float]] = {}
    for sig_name, real_vals in real_ext["signals"].items():
        sim_vals = sim_ext["signals"].get(sig_name, [])
        if real_vals and sim_vals:
            shift_stats[sig_name] = _signal_shift(real_vals, sim_vals)

    stack_info = real_meta.get("stack") or sim_meta.get("stack") or {}
    stack_obj = {
        "name": str(stack_info.get("name", "fsdw-stack")),
        "git_sha": str(stack_info.get("git_sha", _git_sha())),
    }

    r_track, r_disc = _meta_track_and_discipline(real_meta)
    s_track, s_disc = _meta_track_and_discipline(sim_meta)

    return {
        "vehicle_run_id": str(real_meta.get("run_id", real_dir.name)),
        "twin_run_id": str(sim_meta.get("run_id", sim_dir.name)),
        "replay_run_id": replay_run_id,
        "twin_source": twin_source,
        "circular_flags": list(circular_flags or []),
        "track": r_track or s_track or "unknown-track",
        "discipline": r_disc or s_disc or "autocross",
        "stack": stack_obj,
        "stack_level": stack_level,
        "trajectory": {
            "mean_lateral_deviation_m": round(mean_lat, 4),
            "max_lateral_deviation_m": round(max_lat, 4),
            "speed_profile_rmse_m_s": round(speed_rmse, 4),
        },
        "shift_statistics": shift_stats,
        "replay": replay_result or {},
        "created_at": dt.datetime.now(dt.timezone.utc).isoformat().replace("+00:00", "Z"),
    }


def run_sim_vs_real(
    vehicle_run_dir: Path,
    *,
    output_dir: Path,
    track_layout: Path | None = None,
    rules_path: Path | None = None,
    profile_path: Path | None = None,
    dynamics_backend: str | None = None,
    seed: int = 7,
    max_sim_time_s: float = 90.0,
    run_open_loop_replay: bool = True,
    target_speed: float | None = None,
    max_lat_accel: float = 8.5,
) -> dict[str, Any]:
    """Execute full Sim-vs-Real pipeline: twin track -> closed-loop twin -> open-loop replay -> simreal.json."""
    vdir = Path(vehicle_run_dir).resolve()
    mcap_path = vdir if vdir.is_file() else (vdir / "run.mcap")
    if not mcap_path.exists():
        raise FileNotFoundError(f"Vehicle MCAP not found at {mcap_path}")
    run_root = mcap_path.parent
    vmeta = _load_run_metadata(run_root)

    out_dir = Path(output_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    rules_p = (rules_path or (REPO_ROOT / "spec/examples/rules_fsg_2026.yaml")).resolve()
    profile_p = (profile_path or (REPO_ROOT / "spec/examples/vehicle_profile.yaml")).resolve()

    v_track, v_disc = _meta_track_and_discipline(vmeta)
    discipline = v_disc or "autocross"
    twin_track_path = out_dir / "twin_track.yaml"
    if track_layout is not None:
        twin_track, circular_flags = twin_from_layout(track_layout.resolve(), output_path=twin_track_path)
        twin_source = "layout"
    else:
        twin_track, circular_flags = twin_from_slam_map(
            mcap_path,
            discipline=discipline,
            track_name=f"{v_track or 'slam'}-twin",
            output_path=twin_track_path,
        )
        twin_source = "slam_map"

    # Estimate sensible target speed from vehicle recording if not explicitly given
    if target_speed is None:
        ext = _extract_run_signals(mcap_path)
        vxs = sorted(abs(v) for v in ext["signals"]["vx_m_s"] if v > 0.5)
        if vxs:
            p95 = vxs[int(0.95 * (len(vxs) - 1))]
            target_speed = max(6.0, min(18.0, p95 * 1.05))
        else:
            target_speed = 12.0

    veh_id = str(vmeta.get("run_id", run_root.name))
    twin_run_id = f"{veh_id}-twin"
    sim_res = run_simulation(
        track_path=twin_track_path,
        rules_path=rules_p,
        profile_path=profile_p,
        output_dir=out_dir,
        seed=seed,
        target_speed=float(target_speed),
        max_lat_accel=float(max_lat_accel),
        max_sim_time_s=float(max_sim_time_s),
        run_id=twin_run_id,
        dynamics_backend=dynamics_backend,
    )
    twin_dir = Path(sim_res["run_dir"])

    replay_res: dict[str, Any] = {}
    replay_run_id: str | None = None
    if run_open_loop_replay:
        try:
            replay_res = open_loop_dynamics_check(
                mcap_path=mcap_path,
                profile_path=profile_p,
                dynamics_backend=dynamics_backend,
            )
            replay_run_id = f"{veh_id}-replay"
        except Exception as exc:
            replay_res = {"error": str(exc)}

    report = compare_runs(
        run_root,
        twin_dir,
        twin_source=twin_source,
        circular_flags=circular_flags,
        replay_result=replay_res,
        replay_run_id=replay_run_id,
    )
    # Persist canonical simreal.json in both output_dir and the twin run dir
    report_path = out_dir / "simreal.json"
    report_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
    return report


# ---------------------------------------------------------------------------
# Synthetic vehicle run generator (for testing & offline demos)
# ---------------------------------------------------------------------------


def make_synthetic_vehicle_run(
    track_path: Path,
    output_dir: Path,
    *,
    rules_path: Path | None = None,
    profile_path: Path | None = None,
    run_id: str = "v-demo-vehicle",
    seed: int = 101,
    target_speed: float = 13.5,
    max_lat_accel: float = 7.2,
    max_sim_time_s: float = 45.0,
    include_slam_map: bool = True,
    dynamics_backend: str | None = None,
) -> Path:
    """Generate a realistic synthetic vehicle run directory (`source: vehicle`, no GT topics).

    Simulates a slightly slower/lower-grip car with EKF estimation noise and
    optional `/fsdw/mapping/cones` SLAM snapshot so both `layout` and `slam_map`
    Sim-vs-Real workflows can be demonstrated and tested without real track data.
    """
    out_root = Path(output_dir).resolve()
    out_root.mkdir(parents=True, exist_ok=True)
    rules_p = (rules_path or (REPO_ROOT / "spec/examples/rules_fsg_2026.yaml")).resolve()
    profile_p = (profile_path or (REPO_ROOT / "spec/examples/vehicle_profile.yaml")).resolve()
    track_raw = yaml.safe_load(Path(track_path).read_text(encoding="utf-8"))

    # Run underlying dynamics in a temporary sub-folder, then sanitize into a car-like MCAP
    tmp_id = f"_tmp_{run_id}"
    sim_res = run_simulation(
        track_path=Path(track_path).resolve(),
        rules_path=rules_p,
        profile_path=profile_p,
        output_dir=out_root,
        seed=seed,
        target_speed=target_speed,
        max_lat_accel=max_lat_accel,
        max_sim_time_s=max_sim_time_s,
        run_id=tmp_id,
        dynamics_backend=dynamics_backend,
    )
    tmp_dir = Path(sim_res["run_dir"])
    raw_by_topic = McapReader(tmp_dir / "run.mcap").read_by_topic()

    veh_dir = out_root / run_id
    veh_dir.mkdir(parents=True, exist_ok=True)
    veh_mcap = veh_dir / "run.mcap"
    rng = random.Random(seed + 999)

    with McapWriter(veh_mcap) as writer:
        writer.add_metadata(
            "fsdw_run",
            {
                "run_id": run_id,
                "source": "vehicle",
                "track": str(track_raw["name"]),
                "discipline": str(track_raw["discipline"]),
            },
        )
        ch_odom = writer.register_json_channel("/fsdw/estimation/odometry", "nav_msgs/Odometry")
        ch_cmd = writer.register_json_channel("/fsdw/control/command", "fsdw_msgs/ControlCommand")
        ch_wheels = writer.register_json_channel("/fsdw/vehicle/wheel_speeds", "fsdw_msgs/WheelSpeeds")
        ch_imu = writer.register_json_channel("/fsdw/sensors/imu_main/data", "sensor_msgs/Imu")
        ch_race = writer.register_json_channel("/fsdw/race/state", "fsdw_msgs/RaceState")
        ch_events = writer.register_json_channel("/fsdw/race/events", "fsdw_msgs/RaceEvent")
        ch_laps = writer.register_json_channel("/fsdw/race/laps", "fsdw_msgs/LapResult")
        ch_slam = (
            writer.register_json_channel("/fsdw/mapping/cones", "fsdw_msgs/ConeArray")
            if include_slam_map
            else None
        )

        # Write estimation odometry with temporally correlated EKF drift (Ornstein-Uhlenbeck)
        # instead of uncorrelated white noise (which would cause artificial 50 Hz pose jitter).
        dx_bias = 0.0
        dy_bias = 0.0
        dvx_bias = 0.0
        dr_bias = 0.0
        alpha_pos = 0.025  # ~0.8 s correlation time at 50 Hz -> smooth EKF drift, ~0.06 m RMS
        sigma_pos = 0.06 * math.sqrt(2.0 * alpha_pos)
        alpha_vel = 0.05
        sigma_vx = 0.05 * math.sqrt(2.0 * alpha_vel)
        sigma_r = 0.008 * math.sqrt(2.0 * alpha_vel)
        for seq, (t_ns, m) in enumerate(raw_by_topic.get("/fsdw/ground_truth/odometry", [])):
            dx_bias = (1.0 - alpha_pos) * dx_bias + rng.gauss(0.0, sigma_pos)
            dy_bias = (1.0 - alpha_pos) * dy_bias + rng.gauss(0.0, sigma_pos)
            dvx_bias = (1.0 - alpha_vel) * dvx_bias + rng.gauss(0.0, sigma_vx)
            dr_bias = (1.0 - alpha_vel) * dr_bias + rng.gauss(0.0, sigma_r)
            est = dict(m)
            est["x"] = float(m["x"]) + dx_bias
            est["y"] = float(m["y"]) + dy_bias
            est["vx"] = max(0.0, float(m.get("vx", 0.0)) + dvx_bias)
            est["yaw_rate"] = float(m.get("yaw_rate", 0.0)) + dr_bias
            writer.write_json_message(ch_odom, t_ns, est, sequence=seq)

        for topic, ch in (
            ("/fsdw/control/command", ch_cmd),
            ("/fsdw/vehicle/wheel_speeds", ch_wheels),
            ("/fsdw/sensors/imu_main/data", ch_imu),
            ("/fsdw/race/state", ch_race),
            ("/fsdw/race/events", ch_events),
            ("/fsdw/race/laps", ch_laps),
        ):
            for seq, (t_ns, m) in enumerate(raw_by_topic.get(topic, [])):
                writer.write_json_message(ch, t_ns, m, sequence=seq)

        if ch_slam is not None:
            # Emit a slightly noisy SLAM cone map snapshot near the end of the run
            odom_list = raw_by_topic.get("/fsdw/ground_truth/odometry", [])
            t_last = odom_list[-1][0] if odom_list else 1_000_000_000
            slam_cones = [
                {
                    "id": int(c["id"]),
                    "x": round(float(c["x"]) + rng.gauss(0.0, 0.07), 3),
                    "y": round(float(c["y"]) + rng.gauss(0.0, 0.07), 3),
                    "z": 0.0,
                    "color": str(c["color"]),
                }
                for c in track_raw.get("cones", [])
            ]
            writer.write_json_message(ch_slam, t_last, {"cones": slam_cones}, sequence=0)

    # Remove temporary sim folder
    import shutil

    shutil.rmtree(tmp_dir, ignore_errors=True)

    # Audit, evaluate, and write run_metadata.json + metrics.json + report.html
    profile_raw = yaml.safe_load(profile_p.read_text(encoding="utf-8"))
    audit = audit_mcap(veh_mcap, recording_profile="ci_minimal", vehicle_profile=profile_raw)
    cl_pts = [(float(p["x"]), float(p["y"])) for p in track_raw.get("centerline", [])]
    metrics = evaluate_mcap_run(
        veh_mcap,
        centerline=cl_pts or None,
        closed_loop=bool(track_raw.get("closed_loop", False)),
    )
    mcap_sha256 = hashlib.sha256(veh_mcap.read_bytes()).hexdigest()

    meta = dict(sim_res["metadata_obj"])
    meta["run_id"] = run_id
    meta["source"] = "vehicle"
    meta["created_at"] = dt.datetime.now(dt.timezone.utc).isoformat().replace("+00:00", "Z")
    meta["artifacts"] = {
        "mcap": str(veh_mcap),
        "report": str(veh_dir / "report.html"),
        "mcap_sha256": mcap_sha256,
    }
    meta["audit"] = audit
    meta.pop("sim_config", None)

    veh_traj = [
        (float(m["x"]), float(m["y"]), float(m.get("vx", 0.0)))
        for _, m in raw_by_topic.get("/fsdw/ground_truth/odometry", [])
    ]
    veh_events = [m for _, m in raw_by_topic.get("/fsdw/race/events", [])]
    veh_laps = [m for _, m in raw_by_topic.get("/fsdw/race/laps", [])]

    (veh_dir / "metadata.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    (veh_dir / "run_metadata.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    (veh_dir / "metrics.json").write_text(json.dumps(metrics, indent=2), encoding="utf-8")
    render_html_report(
        out_path=veh_dir / "report.html",
        metadata=meta,
        summary=sim_res["summary"],
        cones=track_raw.get("cones", []),
        trajectory=veh_traj,
        laps=veh_laps,
        events=veh_events,
        metrics=metrics,
    )
    return veh_dir


# ---------------------------------------------------------------------------
# CLI subcommands
# ---------------------------------------------------------------------------


def _print_report_summary(report: dict[str, Any], out_path: Path) -> None:
    sl = report["stack_level"]
    tr = report["trajectory"]
    print(f"Sim-vs-Real Report: {report['vehicle_run_id']} vs {report['twin_run_id']}")
    print(f"Track:      {report['track']} ({report['discipline']}, twin_source={report['twin_source']})")
    if report["circular_flags"]:
        for flag in report["circular_flags"]:
            print(f"WARNING:    {flag}")
    print(
        f"Elapsed:    real={sl['elapsed_time_s']['real']} s | sim={sl['elapsed_time_s']['sim']} s | "
        f"delta={sl['elapsed_time_s']['delta']} s"
    )
    if sl["best_lap_s"]["real"] is not None or sl["best_lap_s"]["sim"] is not None:
        print(
            f"Best Lap:   real={sl['best_lap_s']['real']} s | sim={sl['best_lap_s']['sim']} s | "
            f"delta={sl['best_lap_s']['delta']} s"
        )
    print(
        f"Trajectory: mean_lat_dev={tr['mean_lateral_deviation_m']:.3f} m | "
        f"max_lat_dev={tr['max_lateral_deviation_m']:.3f} m | "
        f"speed_RMSE={tr['speed_profile_rmse_m_s']:.3f} m/s"
    )
    for sig, st in report["shift_statistics"].items():
        print(
            f"Shift [{sig}]: KS={st['ks_statistic']:.3f} | W1={st['wasserstein_1']:.3f} "
            f"(real={st['real_mean']:.2f}±{st['real_std']:.2f}, sim={st['sim_mean']:.2f}±{st['sim_std']:.2f})"
        )
    rp = report.get("replay") or {}
    if "position_rmse_m" in rp:
        print(
            f"Open-Loop:  pos_RMSE={rp['position_rmse_m']:.3f} m | "
            f"vx_RMSE={rp['vx_rmse_m_s']:.3f} m/s | yaw_rate_RMSE={rp['yaw_rate_rmse_rad_s']:.3f} rad/s"
        )
    print(f"Saved:      {out_path}")


def _cmd_simreal_compare(args: argparse.Namespace) -> int:
    report = run_sim_vs_real(
        vehicle_run_dir=args.vehicle_run,
        output_dir=args.out,
        track_layout=args.track,
        rules_path=args.rules,
        profile_path=args.profile,
        dynamics_backend=args.dynamics,
        seed=args.seed,
        max_sim_time_s=args.max_time,
        run_open_loop_replay=not args.no_replay,
        target_speed=args.target_speed,
    )
    _print_report_summary(report, args.out.resolve() / "simreal.json")
    return 0


def _cmd_simreal_demo(args: argparse.Namespace) -> int:
    out_dir = args.out.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    track_p = args.track.resolve()
    veh_dir = make_synthetic_vehicle_run(
        track_path=track_p,
        output_dir=out_dir,
        rules_path=args.rules.resolve(),
        profile_path=args.profile.resolve(),
        run_id=args.vehicle_run_id,
        seed=args.seed + 100,
        target_speed=args.vehicle_speed,
        max_lat_accel=args.vehicle_lat_accel,
        max_sim_time_s=args.max_time,
        include_slam_map=True,
        dynamics_backend=args.dynamics,
    )
    report = run_sim_vs_real(
        vehicle_run_dir=veh_dir,
        output_dir=out_dir,
        track_layout=None if args.from_slam else track_p,
        rules_path=args.rules.resolve(),
        profile_path=args.profile.resolve(),
        dynamics_backend=args.dynamics,
        seed=args.seed,
        max_sim_time_s=args.max_time,
        target_speed=args.sim_speed,
    )
    _print_report_summary(report, out_dir / "simreal.json")
    return 0


def register_cli(subparsers: argparse._SubParsersAction) -> None:  # type: ignore[type-arg]
    """Register `fsdw simreal {compare,demo}` subcommands."""
    p_sr = subparsers.add_parser("simreal", help="Sim-vs-Real twin simulation and shift comparison")
    sr_sub = p_sr.add_subparsers(dest="simreal_cmd", required=True)

    p_cmp = sr_sub.add_parser("compare", help="Compare a real/vehicle run against a digital twin sim")
    p_cmp.add_argument("vehicle_run", type=Path, help="Vehicle run directory or run.mcap")
    p_cmp.add_argument("--out", type=Path, required=True, help="Output directory for twin run and simreal.json")
    p_cmp.add_argument("--track", type=Path, default=None, help="Known track layout YAML (omit to build from SLAM map)")
    p_cmp.add_argument("--rules", type=Path, default=REPO_ROOT / "spec/examples/rules_fsg_2026.yaml")
    p_cmp.add_argument("--profile", type=Path, default=REPO_ROOT / "spec/examples/vehicle_profile.yaml")
    p_cmp.add_argument("--dynamics", type=str, default=None)
    p_cmp.add_argument("--seed", type=int, default=7)
    p_cmp.add_argument("--max-time", type=float, default=90.0)
    p_cmp.add_argument("--target-speed", type=float, default=None)
    p_cmp.add_argument("--no-replay", action="store_true", help="Skip open-loop dynamics check")
    p_cmp.set_defaults(func=_cmd_simreal_compare)

    p_demo = sr_sub.add_parser("demo", help="Generate a synthetic vehicle run and run full Sim-vs-Real comparison")
    p_demo.add_argument(
        "--track",
        type=Path,
        default=REPO_ROOT / "spec/examples/track_trackdrive.yaml",
        help="Track YAML to simulate",
    )
    p_demo.add_argument("--out", type=Path, default=REPO_ROOT / "runs/simreal-demo", help="Output directory")
    p_demo.add_argument("--rules", type=Path, default=REPO_ROOT / "spec/examples/rules_fsg_2026.yaml")
    p_demo.add_argument("--profile", type=Path, default=REPO_ROOT / "spec/examples/vehicle_profile.yaml")
    p_demo.add_argument("--dynamics", type=str, default=None)
    p_demo.add_argument("--from-slam", action="store_true", help="Reconstruct twin track from /fsdw/mapping/cones")
    p_demo.add_argument("--vehicle-run-id", type=str, default="v-demo-trackdrive")
    p_demo.add_argument("--vehicle-speed", type=float, default=13.5)
    p_demo.add_argument("--vehicle-lat-accel", type=float, default=7.0)
    p_demo.add_argument("--sim-speed", type=float, default=15.0)
    p_demo.add_argument("--seed", type=int, default=7)
    p_demo.add_argument("--max-time", type=float, default=45.0)
    p_demo.set_defaults(func=_cmd_simreal_demo)
