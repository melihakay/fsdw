"""Module-level and stack-level evaluation metrics per FSD Workbench System Design.

Implements:
  - Optimal Hungarian (Kuhn-Munkres) cone matching with distance gate, range buckets,
    and separate color-error reporting (TP requires both spatial match and color match).
  - Trajectory error: ATE (Absolute Trajectory Error) and RPE (Relative Pose Error).
  - Filter consistency: NEES (computed strictly when covariance is provided; None otherwise).
  - Planning/Control centerline deviation.
  - Trackdrive Lap 1 (exploration) vs Racing Laps (2..N) split.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

from fsdw.mcap_reader import McapReader


def _wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def hungarian_assignment(cost_matrix: list[list[float]]) -> list[tuple[int, int]]:
    """Pure-Python O(n^3) Jonker-Volgenant / Hungarian optimal minimum-cost assignment.

    Handles rectangular matrices cleanly without external SciPy dependency.
    Returns list of (row_idx, col_idx) pairs.
    """
    if not cost_matrix or not cost_matrix[0]:
        return []
    n_rows = len(cost_matrix)
    n_cols = len(cost_matrix[0])
    transposed = False
    if n_rows > n_cols:
        cost_matrix = [[cost_matrix[r][c] for r in range(n_rows)] for c in range(n_cols)]
        n_rows, n_cols = n_cols, n_rows
        transposed = True

    u = [0.0] * (n_rows + 1)
    v = [0.0] * (n_cols + 1)
    p = [0] * (n_cols + 1)
    way = [0] * (n_cols + 1)

    for i in range(1, n_rows + 1):
        p[0] = i
        j0 = 0
        minv = [float("inf")] * (n_cols + 1)
        used = [False] * (n_cols + 1)
        while True:
            used[j0] = True
            i0 = p[j0]
            delta = float("inf")
            j1 = 0
            row_i0 = cost_matrix[i0 - 1]
            for j in range(1, n_cols + 1):
                if not used[j]:
                    cur = row_i0[j - 1] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j] = cur
                        way[j] = j0
                    if minv[j] < delta:
                        delta = minv[j]
                        j1 = j
            for j in range(n_cols + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break

    pairs: list[tuple[int, int]] = []
    for j in range(1, n_cols + 1):
        if p[j] != 0:
            r, c = p[j] - 1, j - 1
            pairs.append((c, r) if transposed else (r, c))
    return pairs


def evaluate_cone_frame(
    detections: list[dict[str, Any]],
    ground_truth: list[dict[str, Any]],
    gate_m: float = 1.0,
) -> dict[str, Any]:
    """Match detected cones against ground truth using Hungarian assignment.

    Per System Design:
      - A spatial match within `gate_m` counts as a True Positive ONLY if color also matches.
      - Spatial matches with wrong color are counted as `color_errors` (and as FP+FN for strict P/R).
    """
    n_det = len(detections)
    n_gt = len(ground_truth)
    if n_det == 0 and n_gt == 0:
        return {
            "tp": 0,
            "fp": 0,
            "fn": 0,
            "spatial_matches": 0,
            "color_errors": 0,
            "position_errors_m": [],
            "buckets": {},
        }

    large_cost = gate_m * 100.0 + 1e3
    cost = [
        [
            math.hypot(d["x"] - g["x"], d["y"] - g["y"])
            for g in ground_truth
        ]
        for d in detections
    ]
    # Replace distances beyond gate with sentinel so assignment prefers valid gated matches
    gated_cost = [[c if c <= gate_m else large_cost for c in row] for row in cost]
    pairs = hungarian_assignment(gated_cost)

    matched_det: set[int] = set()
    matched_gt: set[int] = set()
    tp = 0
    color_errors = 0
    pos_errors: list[float] = []

    def bucket_name(x: float, y: float) -> str:
        r = math.hypot(x, y)
        if r < 10.0:
            return "0_10m"
        if r < 20.0:
            return "10_20m"
        return "20m_plus"

    buckets: dict[str, dict[str, int]] = {
        "0_10m": {"tp": 0, "fp": 0, "fn": 0, "color_errors": 0},
        "10_20m": {"tp": 0, "fp": 0, "fn": 0, "color_errors": 0},
        "20m_plus": {"tp": 0, "fp": 0, "fn": 0, "color_errors": 0},
    }

    for di, gi in pairs:
        dist = cost[di][gi]
        if dist <= gate_m:
            matched_det.add(di)
            matched_gt.add(gi)
            pos_errors.append(dist)
            b = bucket_name(ground_truth[gi]["x"], ground_truth[gi]["y"])
            if detections[di].get("color") == ground_truth[gi].get("color"):
                tp += 1
                buckets[b]["tp"] += 1
            else:
                color_errors += 1
                buckets[b]["color_errors"] += 1
                buckets[b]["fp"] += 1
                buckets[b]["fn"] += 1

    for di in range(n_det):
        if di not in matched_det:
            b = bucket_name(detections[di]["x"], detections[di]["y"])
            buckets[b]["fp"] += 1

    for gi in range(n_gt):
        if gi not in matched_gt:
            b = bucket_name(ground_truth[gi]["x"], ground_truth[gi]["y"])
            buckets[b]["fn"] += 1

    spatial_matches = len(matched_det)
    fp = (n_det - spatial_matches) + color_errors
    fn = (n_gt - spatial_matches) + color_errors
    return {
        "tp": tp,
        "fp": fp,
        "fn": fn,
        "spatial_matches": spatial_matches,
        "color_errors": color_errors,
        "position_errors_m": pos_errors,
        "buckets": buckets,
    }


def summarize_perception(frame_results: list[dict[str, Any]]) -> dict[str, Any]:
    tp = sum(f["tp"] for f in frame_results)
    fp = sum(f["fp"] for f in frame_results)
    fn = sum(f["fn"] for f in frame_results)
    spatial = sum(f["spatial_matches"] for f in frame_results)
    color_err = sum(f["color_errors"] for f in frame_results)
    errs = [e for f in frame_results for e in f["position_errors_m"]]

    def _pr(t: int, f_p: int, f_n: int) -> tuple[float | None, float | None]:
        prec = t / (t + f_p) if (t + f_p) > 0 else None
        rec = t / (t + f_n) if (t + f_n) > 0 else None
        return prec, rec

    prec, rec = _pr(tp, fp, fn)
    by_range: dict[str, Any] = {}
    for b in ("0_10m", "10_20m", "20m_plus"):
        btp = sum(f["buckets"].get(b, {}).get("tp", 0) for f in frame_results)
        bfp = sum(f["buckets"].get(b, {}).get("fp", 0) for f in frame_results)
        bfn = sum(f["buckets"].get(b, {}).get("fn", 0) for f in frame_results)
        bce = sum(f["buckets"].get(b, {}).get("color_errors", 0) for f in frame_results)
        bp, br = _pr(btp, bfp, bfn)
        by_range[b] = {
            "tp": btp,
            "fp": bfp,
            "fn": bfn,
            "color_errors": bce,
            "precision": bp,
            "recall": br,
        }

    return {
        "frames": len(frame_results),
        "tp": tp,
        "fp": fp,
        "fn": fn,
        "precision": prec,
        "recall": rec,
        "color_accuracy": (tp / spatial) if spatial > 0 else None,
        "color_errors": color_err,
        "position_rmse_m": math.sqrt(sum(e * e for e in errs) / len(errs)) if errs else None,
        "position_mean_m": (sum(errs) / len(errs)) if errs else None,
        "by_range": by_range,
    }


def compute_trajectory_metrics(
    est_poses: list[dict[str, Any]],
    gt_poses: list[dict[str, Any]],
    rpe_step: int = 10,
) -> dict[str, Any]:
    """Compute ATE, RPE, and NEES (strictly None if covariances are absent/zero)."""
    n = min(len(est_poses), len(gt_poses))
    if n == 0:
        return {
            "samples": 0,
            "ate_rmse_m": None,
            "ate_max_m": None,
            "heading_rmse_rad": None,
            "rpe_trans_rmse_m": None,
            "rpe_rot_rmse_rad": None,
            "nees_mean": None,
            "nees_status": "unavailable",
        }

    pos_sq: list[float] = []
    hdg_sq: list[float] = []
    nees_vals: list[float] = []

    for i in range(n):
        e = est_poses[i]
        g = gt_poses[i]
        dx = float(e["x"]) - float(g["x"])
        dy = float(e["y"]) - float(g["y"])
        dyaw = _wrap_angle(float(e.get("yaw", 0.0)) - float(g.get("yaw", 0.0)))
        pos_sq.append(dx * dx + dy * dy)
        hdg_sq.append(dyaw * dyaw)

        # NEES on 2D position (or 3D x, y, yaw) ONLY when positive-definite covariance is published
        cov = e.get("covariance_xy")
        if cov is not None and len(cov) == 4:
            a, b, c, d = (float(cov[0]), float(cov[1]), float(cov[2]), float(cov[3]))
            det = a * d - b * c
            if a > 0.0 and d > 0.0 and det > 1e-12:
                # [dx dy] * cov^-1 * [dx dy]^T
                inv_a = d / det
                inv_b = -b / det
                inv_c = -c / det
                inv_d = a / det
                nees = dx * (inv_a * dx + inv_b * dy) + dy * (inv_c * dx + inv_d * dy)
                nees_vals.append(nees)

    rpe_t_sq: list[float] = []
    rpe_r_sq: list[float] = []
    if n > rpe_step:
        for i in range(n - rpe_step):
            e0, e1 = est_poses[i], est_poses[i + rpe_step]
            g0, g1 = gt_poses[i], gt_poses[i + rpe_step]
            de_x = float(e1["x"]) - float(e0["x"])
            de_y = float(e1["y"]) - float(e0["y"])
            dg_x = float(g1["x"]) - float(g0["x"])
            dg_y = float(g1["y"]) - float(g0["y"])
            rpe_t_sq.append((de_x - dg_x) ** 2 + (de_y - dg_y) ** 2)
            de_yaw = _wrap_angle(float(e1.get("yaw", 0.0)) - float(e0.get("yaw", 0.0)))
            dg_yaw = _wrap_angle(float(g1.get("yaw", 0.0)) - float(g0.get("yaw", 0.0)))
            rpe_r_sq.append(_wrap_angle(de_yaw - dg_yaw) ** 2)

    return {
        "samples": n,
        "ate_rmse_m": math.sqrt(sum(pos_sq) / n),
        "ate_max_m": math.sqrt(max(pos_sq)),
        "heading_rmse_rad": math.sqrt(sum(hdg_sq) / n),
        "rpe_trans_rmse_m": math.sqrt(sum(rpe_t_sq) / len(rpe_t_sq)) if rpe_t_sq else None,
        "rpe_rot_rmse_rad": math.sqrt(sum(rpe_r_sq) / len(rpe_r_sq)) if rpe_r_sq else None,
        "nees_mean": (sum(nees_vals) / len(nees_vals)) if nees_vals else None,
        "nees_status": "available" if nees_vals else "unavailable",
    }


def compute_centerline_deviation(
    gt_poses: list[dict[str, Any]],
    centerline: list[tuple[float, float]],
    closed_loop: bool = False,
) -> dict[str, float | None]:
    if not gt_poses or len(centerline) < 2:
        return {"rmse_m": None, "max_m": None}

    segs = [(centerline[i], centerline[i + 1]) for i in range(len(centerline) - 1)]
    if closed_loop:
        segs.append((centerline[-1], centerline[0]))

    dists_sq: list[float] = []
    for p in gt_poses:
        px, py = float(p["x"]), float(p["y"])
        best = float("inf")
        for (ax, ay), (bx, by) in segs:
            abx, aby = bx - ax, by - ay
            len2 = abx * abx + aby * aby
            t = 0.0 if len2 < 1e-12 else max(0.0, min(1.0, ((px - ax) * abx + (py - ay) * aby) / len2))
            dx = px - (ax + t * abx)
            dy = py - (ay + t * aby)
            d2 = dx * dx + dy * dy
            if d2 < best:
                best = d2
        dists_sq.append(best)

    return {
        "rmse_m": math.sqrt(sum(dists_sq) / len(dists_sq)),
        "max_m": math.sqrt(max(dists_sq)),
    }


def summarize_trackdrive_laps(laps: list[dict[str, Any]]) -> dict[str, Any]:
    """Split Trackdrive Lap 1 (exploration & mapping) from racing laps (2..N)."""
    if not laps:
        return {
            "total_laps": 0,
            "exploration_lap": None,
            "racing_laps": {
                "count": 0,
                "mean_time_s": None,
                "best_time_s": None,
                "total_penalties_s": 0.0,
            },
        }

    exp_laps = [l for l in laps if l.get("is_exploration_lap")]
    race_laps = [l for l in laps if not l.get("is_exploration_lap")]
    exp = exp_laps[0] if exp_laps else None

    r_times = [float(l["lap_time"]) for l in race_laps]
    return {
        "total_laps": len(laps),
        "exploration_lap": {
            "lap_time_s": float(exp["lap_time"]),
            "cones_hit": int(exp["cones_hit"]),
            "off_course_count": int(exp["off_course_count"]),
            "penalty_time_s": float(exp["penalty_time"]),
        }
        if exp
        else None,
        "racing_laps": {
            "count": len(race_laps),
            "mean_time_s": (sum(r_times) / len(r_times)) if r_times else None,
            "best_time_s": min(r_times) if r_times else None,
            "total_penalties_s": sum(float(l["penalty_time"]) for l in race_laps),
        },
    }


def evaluate_mcap_run(
    mcap_path: Path,
    centerline: list[tuple[float, float]] | None = None,
    closed_loop: bool = False,
) -> dict[str, Any]:
    """Compute complete stack & module metrics directly from a recorded MCAP file."""
    reader = McapReader(mcap_path)
    by_topic = reader.read_by_topic()

    gt_odom = [p for _, p in by_topic.get("/fsdw/ground_truth/odometry", [])]
    est_odom = [p for _, p in by_topic.get("/fsdw/estimation/odometry", [])]
    laps = [p for _, p in by_topic.get("/fsdw/race/laps", [])]
    events = [p for _, p in by_topic.get("/fsdw/race/events", [])]
    race_states = [p for _, p in by_topic.get("/fsdw/race/state", [])]

    peak_speed = max((float(p.get("vx", 0.0)) for p in gt_odom), default=0.0)
    final_race = race_states[-1] if race_states else {}

    cl_dev = (
        compute_centerline_deviation(gt_odom, centerline, closed_loop=closed_loop)
        if centerline
        else {"rmse_m": None, "max_m": None}
    )

    return {
        "mcap_metadata": reader.metadata.get("fsdw.run", {}),
        "samples": len(gt_odom),
        "stack": {
            "status": final_race.get("status", "UNKNOWN"),
            "elapsed_time_s": float(final_race.get("elapsed_time", 0.0)),
            "cones_hit": int(final_race.get("cones_hit", 0)),
            "off_course_count": int(final_race.get("off_course_count", 0)),
            "penalty_time_s": float(final_race.get("penalty_time", 0.0)),
            "peak_speed_m_s": peak_speed,
            "event_count": len(events),
        },
        "laps": summarize_trackdrive_laps(laps),
        "planning_control": {
            "centerline_rmse_m": cl_dev["rmse_m"],
            "centerline_max_m": cl_dev["max_m"],
        },
        "estimation": compute_trajectory_metrics(est_odom, gt_odom) if est_odom else {
            "samples": 0,
            "ate_rmse_m": None,
            "ate_max_m": None,
            "heading_rmse_rad": None,
            "rpe_trans_rmse_m": None,
            "rpe_rot_rmse_rad": None,
            "nees_mean": None,
            "nees_status": "unavailable",
        },
    }
