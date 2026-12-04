"""Open-loop dynamics check (`fsdw replay`) and vehicle System Identification (`fsdw sysid`).

Implements Phase 3 validation tools from the System Design:
  - Open-loop dynamics check: feeds logged /fsdw/control/command into _fsdw_core dynamics
    starting from the initial recorded pose and compares predicted vs recorded states.
  - SysID parameter fitting:
      1. Coast-down manoeuvre -> rolling resistance (c_r) & aerodynamic drag (Cd * A)
      2. Steady-state skidpad -> understeer gradient K_us (rad / (m/s^2))
      3. Step-steer -> steady-state yaw-rate gain (r / delta)
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

from fsdw.mcap_reader import McapReader
from fsdw.runner import _import_core, load_vehicle_profile

GRAVITY = 9.80665


def open_loop_dynamics_check(
    mcap_path: Path,
    profile_path: Path,
    dynamics_backend: str | None = None,
) -> dict[str, Any]:
    """Feed logged /fsdw/control/command open-loop into _fsdw_core and compare against logged states."""
    core = _import_core()
    vp, sensor_cfg, profile_raw = load_vehicle_profile(core, profile_path)

    reader = McapReader(mcap_path)
    by_topic = reader.read_by_topic()
    gt_msgs = by_topic.get("/fsdw/ground_truth/odometry", []) or by_topic.get("/fsdw/estimation/odometry", [])
    cmd_msgs = by_topic.get("/fsdw/control/command", [])
    if len(gt_msgs) < 2 or len(cmd_msgs) < 2:
        raise ValueError("MCAP must contain odometry and /fsdw/control/command for open-loop replay")

    t0_state = gt_msgs[0][1]
    # Build minimal track rooted at the initial recorded pose
    track = core.Track()
    track.name = "open-loop-replay"
    track.discipline = "manual"
    sp = core.Pose6Dof()
    sp.x = float(t0_state["x"])
    sp.y = float(t0_state["y"])
    sp.yaw = float(t0_state.get("yaw", 0.0))
    track.start_pose = sp

    rules = core.DisciplineRules()
    rules.dnf_timeout_s = 1e6
    rules.stop_required = False

    af = core.AutoFollowConfig()
    oc = core.OrchestratorConfig()
    oc.dynamics_backend = dynamics_backend or profile_raw["dynamics"]["backend"]
    oc.drive_mode = core.DriveMode.AUTONOMOUS
    oc.clock_mode = core.ClockMode.STEP_SYNCED
    oc.steering_delay_ms = 0.0  # logged /fsdw/control/command in run.mcap is already post-delay
    oc.drive_delay_ms = 0.0
    oc.brake_delay_ms = 0.0
    oc.lidar.enabled = False
    oc.start_immediately = True

    orch = core.Orchestrator(track, rules, vp, sensor_cfg, af, oc)

    pos_sq: list[float] = []
    vx_sq: list[float] = []
    yaw_rate_sq: list[float] = []
    n = min(len(gt_msgs), len(cmd_msgs))

    for i in range(n):
        c_raw = cmd_msgs[i][1]
        cmd = core.ControlCommand()
        cmd.stamp = float(c_raw.get("stamp", i * oc.control_dt_s))
        cmd.steering_angle = float(c_raw.get("steering_angle", 0.0))
        cmd.longitudinal_mode = core.LongitudinalMode.ACCELERATION
        cmd.acceleration = float(c_raw.get("acceleration", 0.0))

        out = orch.step(cmd)
        ref = gt_msgs[i][1]
        dx = out.ground_truth.pose.x - float(ref["x"])
        dy = out.ground_truth.pose.y - float(ref["y"])
        pos_sq.append(dx * dx + dy * dy)
        vx_sq.append((out.ground_truth.vx - float(ref.get("vx", 0.0))) ** 2)
        yaw_rate_sq.append((out.ground_truth.yaw_rate - float(ref.get("yaw_rate", 0.0))) ** 2)

    return {
        "samples": n,
        "dynamics_backend": orch.dynamics_backend_name(),
        "position_rmse_m": math.sqrt(sum(pos_sq) / n),
        "position_max_m": math.sqrt(max(pos_sq)),
        "vx_rmse_m_s": math.sqrt(sum(vx_sq) / n),
        "yaw_rate_rmse_rad_s": math.sqrt(sum(yaw_rate_sq) / n),
    }


def fit_coast_down(
    samples: list[tuple[float, float]],
    mass_kg: float = 210.0,
    air_density: float = 1.225,
) -> dict[str, float]:
    """Fit rolling resistance c_r and drag_coeff_area (Cd*A) from coast-down (v, ax) pairs.

    Model: -ax = c_r * g + (0.5 * rho / m) * (Cd * A) * v^2
    Solved via ordinary least squares y = b0 + b1 * x where x = v^2, y = -ax.
    """
    if len(samples) < 2:
        raise ValueError("Need at least 2 (v, ax) samples for coast-down fit")
    xs = [v * v for v, _ in samples]
    ys = [-ax for _, ax in samples]
    n = float(len(samples))
    sx = sum(xs)
    sy = sum(ys)
    sxx = sum(x * x for x in xs)
    sxy = sum(x * y for x, y in zip(xs, ys))
    denom = n * sxx - sx * sx
    if abs(denom) < 1e-12:
        raise ValueError("Degenerate coast-down velocity spread (all speeds identical)")
    b1 = (n * sxy - sx * sy) / denom
    b0 = (sy - b1 * sx) / n

    c_r = max(0.0, b0 / GRAVITY)
    cd_a = max(0.0, b1 * mass_kg / (0.5 * air_density))
    residuals = [(y - (b0 + b1 * x)) ** 2 for x, y in zip(xs, ys)]
    return {
        "rolling_resistance": c_r,
        "drag_coeff_area": cd_a,
        "fit_rmse_m_s2": math.sqrt(sum(residuals) / len(residuals)),
        "samples": len(samples),
    }


def fit_skidpad_understeer(
    samples: list[tuple[float, float, float, float]],
    wheelbase_m: float = 1.55,
) -> dict[str, float]:
    """Fit understeer gradient K_us (rad / (m/s^2)) from steady-state skidpad samples.

    Each sample is (speed_m_s, steering_rad, yaw_rate_rad_s, ay_m_s2).
    Model: delta - L * (r / v) = K_us * ay  (Ackermann excess steering vs lateral accel).
    """
    valid = [(v, d, r, ay) for v, d, r, ay in samples if abs(v) > 2.0 and abs(ay) > 0.5]
    if len(valid) < 2:
        raise ValueError("Need at least 2 steady-state skidpad samples with v > 2 m/s, |ay| > 0.5 m/s^2")
    num = sum(ay * (d - wheelbase_m * (r / v)) for v, d, r, ay in valid)
    den = sum(ay * ay for _, _, _, ay in valid)
    k_us = num / max(1e-12, den)
    max_ay = max(abs(ay) for _, _, _, ay in valid)
    return {
        "understeer_gradient_rad_per_mps2": k_us,
        "understeer_gradient_deg_per_g": math.degrees(k_us) * GRAVITY,
        "peak_lateral_accel_m_s2": max_ay,
        "estimated_peak_mu": max_ay / GRAVITY,
        "samples": len(valid),
    }
