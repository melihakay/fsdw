"""Deterministic procedural FSG-compliant track generator & validator.

Generates closed-loop Formula Student Autocross / Trackdrive circuits that obey
FSG track layout rules (width >= 3.0 m, minimum radius >= 4.5 m, maximum
straight <= 80 m, lap length 200-500 m, non-self-intersecting corridor with
clearance, cone spacing <= 5.0 m denser in turns, blue left / yellow right /
orange_large start-finish) and conform strictly to `spec/schemas/track.schema.json`.

CLI integration (auto-registered via `fsdw.cli._register_plugins`):
  - `fsdw track generate --seed 7 --out track.yaml`
  - `fsdw track validate path/to/track.yaml`
"""

from __future__ import annotations

import argparse
import json
import math
import random
from pathlib import Path
from typing import Any

import yaml


def _color_from_str(core: Any, s: str) -> Any:
    return {
        "blue": core.ConeColor.BLUE,
        "yellow": core.ConeColor.YELLOW,
        "orange_small": core.ConeColor.ORANGE_SMALL,
        "orange_large": core.ConeColor.ORANGE_LARGE,
    }.get(s, core.ConeColor.UNKNOWN)


def track_dict_to_core(core: Any, raw: dict[str, Any]) -> Any:
    """Convert a canonical track dictionary (matching track.schema.json) into `_fsdw_core.Track`."""
    t = core.Track()
    t.name = str(raw["name"])
    t.discipline = str(raw["discipline"])
    t.closed_loop = bool(raw.get("closed_loop", False))

    sp = core.Pose6Dof()
    sp.x = float(raw["start_pose"]["x"])
    sp.y = float(raw["start_pose"]["y"])
    sp.yaw = float(raw["start_pose"]["yaw"])
    t.start_pose = sp

    lines = []
    for tl in raw.get("timing_lines", []):
        line = core.TimingLine()
        line.name = str(tl["name"])
        line.role = str(tl["role"])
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
        cone.color = _color_from_str(core, str(c["color"]))
        cones.append(cone)
    t.cones = cones

    t.centerline = [core.Vec2(float(p["x"]), float(p["y"])) for p in raw.get("centerline", [])]
    return t


def _eval_periodic_cubic_bspline(
    ctrl: list[tuple[float, float]], samples_per_seg: int = 32
) -> list[tuple[float, float]]:
    """Evaluate a C2-smooth closed uniform cubic B-spline through periodic control points."""
    n = len(ctrl)
    pts: list[tuple[float, float]] = []
    for i in range(n):
        p0 = ctrl[(i - 1) % n]
        p1 = ctrl[i]
        p2 = ctrl[(i + 1) % n]
        p3 = ctrl[(i + 2) % n]
        for k in range(samples_per_seg):
            u = k / samples_per_seg
            u2 = u * u
            u3 = u2 * u
            b0 = (1.0 - u) ** 3 / 6.0
            b1 = (3.0 * u3 - 6.0 * u2 + 4.0) / 6.0
            b2 = (-3.0 * u3 + 3.0 * u2 + 3.0 * u + 1.0) / 6.0
            b3 = u3 / 6.0
            x = b0 * p0[0] + b1 * p1[0] + b2 * p2[0] + b3 * p3[0]
            y = b0 * p0[1] + b1 * p1[1] + b2 * p2[1] + b3 * p3[1]
            pts.append((x, y))
    return pts


def _polyline_arc_lengths(pts: list[tuple[float, float]], closed: bool = True) -> list[float]:
    n = len(pts)
    s = [0.0]
    count = n if closed else max(0, n - 1)
    for i in range(count):
        p0 = pts[i]
        p1 = pts[(i + 1) % n]
        s.append(s[-1] + math.hypot(p1[0] - p0[0], p1[1] - p0[1]))
    return s


def _resample_closed_polyline(
    pts: list[tuple[float, float]], step_m: float = 1.0
) -> tuple[list[tuple[float, float]], float]:
    s_cum = _polyline_arc_lengths(pts, closed=True)
    total = s_cum[-1]
    if total <= 1e-6:
        return pts, 0.0
    n_out = max(40, int(round(total / step_m)))
    n_in = len(pts)
    out: list[tuple[float, float]] = []
    j = 0
    for i in range(n_out):
        target = total * i / n_out
        while j + 1 < n_in and s_cum[j + 1] <= target:
            j += 1
        seg = max(1e-9, s_cum[j + 1] - s_cum[j])
        frac = (target - s_cum[j]) / seg
        p0 = pts[j]
        p1 = pts[(j + 1) % n_in]
        out.append((p0[0] + frac * (p1[0] - p0[0]), p0[1] + frac * (p1[1] - p0[1])))
    return out, total


def _signed_area(pts: list[tuple[float, float]]) -> float:
    n = len(pts)
    area2 = 0.0
    for i in range(n):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % n]
        area2 += x0 * y1 - x1 * y0
    return 0.5 * area2


def _curvatures_closed(pts: list[tuple[float, float]]) -> list[float]:
    """Compute signed Menger curvature (1/m) at each vertex of a closed polyline."""
    n = len(pts)
    kappas: list[float] = []
    for i in range(n):
        p0 = pts[(i - 1) % n]
        p1 = pts[i]
        p2 = pts[(i + 1) % n]
        ax, ay = p1[0] - p0[0], p1[1] - p0[1]
        bx, by = p2[0] - p1[0], p2[1] - p1[1]
        cx, cy = p2[0] - p0[0], p2[1] - p0[1]
        la = math.hypot(ax, ay)
        lb = math.hypot(bx, by)
        lc = math.hypot(cx, cy)
        denom = la * lb * lc
        if denom < 1e-9:
            kappas.append(0.0)
        else:
            # 2 * signed area = ax*by - ay*bx
            kappas.append(2.0 * (ax * by - ay * bx) / denom)
    return kappas


def _segments_intersect(
    a: tuple[float, float],
    b: tuple[float, float],
    c: tuple[float, float],
    d: tuple[float, float],
) -> bool:
    def cross(o: tuple[float, float], p: tuple[float, float], q: tuple[float, float]) -> float:
        return (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])

    d1 = cross(a, b, c)
    d2 = cross(a, b, d)
    d3 = cross(c, d, a)
    d4 = cross(c, d, b)
    if (d1 > 0.0) != (d2 > 0.0) and (d3 > 0.0) != (d4 > 0.0):
        return True
    return False


def _point_to_polyline_min_dist(
    px: float, py: float, pts: list[tuple[float, float]], closed: bool = True
) -> tuple[float, int, tuple[float, float]]:
    """Return (min_dist, nearest_seg_idx, tangent_unit_vec) to polyline."""
    n = len(pts)
    best_d2 = float("inf")
    best_idx = 0
    best_t = (1.0, 0.0)
    count = n if closed else max(0, n - 1)
    for i in range(count):
        a = pts[i]
        b = pts[(i + 1) % n]
        abx, aby = b[0] - a[0], b[1] - a[1]
        l2 = abx * abx + aby * aby
        if l2 < 1e-12:
            d2 = (px - a[0]) ** 2 + (py - a[1]) ** 2
            tvec = (1.0, 0.0)
        else:
            u = max(0.0, min(1.0, ((px - a[0]) * abx + (py - a[1]) * aby) / l2))
            cx, cy = a[0] + u * abx, a[1] + u * aby
            d2 = (px - cx) ** 2 + (py - cy) ** 2
            inv_l = 1.0 / math.sqrt(l2)
            tvec = (abx * inv_l, aby * inv_l)
        if d2 < best_d2:
            best_d2 = d2
            best_idx = i
            best_t = tvec
    return math.sqrt(best_d2), best_idx, best_t


def _max_straight_length(
    pts: list[tuple[float, float]], kappas: list[float], closed: bool = True, kappa_thresh: float = 1.0 / 60.0
) -> float:
    """Longest contiguous arc length where |curvature| < kappa_thresh (R > 60 m)."""
    n = len(pts)
    if n < 3:
        return 0.0
    seg_lens = [
        math.hypot(pts[(i + 1) % n][0] - pts[i][0], pts[(i + 1) % n][1] - pts[i][1])
        for i in range(n if closed else n - 1)
    ]
    is_straight = [abs(k) < kappa_thresh for k in kappas]
    if all(is_straight):
        return sum(seg_lens)

    best = 0.0
    cur = 0.0
    # Traverse twice on closed loops to handle wrap-around straights
    iters = 2 * n if closed else len(seg_lens)
    for k in range(iters):
        idx = k % n
        if is_straight[idx]:
            cur += seg_lens[idx % len(seg_lens)]
            if cur > best:
                best = cur
        else:
            cur = 0.0
    return min(best, sum(seg_lens))


def _check_clearance_and_intersections(
    pts: list[tuple[float, float]],
    closed: bool,
    min_arc_sep_m: float,
) -> tuple[bool, float]:
    """Return (has_self_intersection, min_non_adjacent_distance_m)."""
    n = len(pts)
    s_cum = _polyline_arc_lengths(pts, closed=closed)
    total = s_cum[-1]
    if n < 4 or total <= 1e-6:
        return False, float("inf")

    # Coarse stride for fast checks when polyline is dense (~1 m spacing)
    step = max(1, int(round(1.0 / max(1e-6, total / n))))
    idxs = list(range(0, n, step))
    m = len(idxs)
    has_inter = False
    min_d2 = float("inf")

    for ii in range(m):
        i = idxs[ii]
        a = pts[i]
        b = pts[idxs[(ii + 1) % m]]
        si = s_cum[i]
        for jj in range(ii + 2, m):
            if closed and ii == 0 and jj == m - 1:
                continue
            j = idxs[jj]
            sj = s_cum[j]
            arc_d = abs(sj - si)
            if closed:
                arc_d = min(arc_d, total - arc_d)
            if arc_d < min_arc_sep_m:
                continue
            c = pts[j]
            d = pts[idxs[(jj + 1) % m]]
            if not has_inter and _segments_intersect(a, b, c, d):
                has_inter = True
            d2 = (a[0] - c[0]) ** 2 + (a[1] - c[1]) ** 2
            if d2 < min_d2:
                min_d2 = d2

    return has_inter, (math.sqrt(min_d2) if min_d2 < float("inf") else float("inf"))


def _align_start_finish(
    pts: list[tuple[float, float]], kappas: list[float]
) -> list[tuple[float, float]]:
    """Rotate/translate closed loop so the straightest segment sits at (0,0) heading +x."""
    n = len(pts)
    # Score each index by peak curvature in a [-10, +6] m window around it
    # (car starts 6 m behind s=0 and crosses s=0 heading +x)
    best_idx = 0
    best_score = float("inf")
    for i in range(n):
        peak = 0.0
        for d in range(-10, 7):
            peak = max(peak, abs(kappas[(i + d) % n]))
        if peak < best_score:
            best_score = peak
            best_idx = i

    # Reorder so best_idx becomes index 0
    ordered = pts[best_idx:] + pts[:best_idx]

    p_prev = ordered[-1]
    p_curr = ordered[0]
    p_next = ordered[1]
    tx = p_next[0] - p_prev[0]
    ty = p_next[1] - p_prev[1]
    yaw0 = math.atan2(ty, tx)
    c0, s0 = math.cos(-yaw0), math.sin(-yaw0)
    x0, y0 = p_curr

    aligned: list[tuple[float, float]] = []
    for px, py in ordered:
        dx, dy = px - x0, py - y0
        aligned.append((dx * c0 - dy * s0, dx * s0 + dy * c0))
    return aligned


def _sample_closed(
    pts: list[tuple[float, float]], s_cum: list[float], total: float, sv: float
) -> tuple[float, float, float, float, float, float]:
    """Return (x, y, tx, ty, nx_left, ny_left) at arc length sv along closed polyline."""
    n = len(pts)
    sm = sv % total
    lo, hi = 0, n
    while lo + 1 < hi:
        mid = (lo + hi) // 2
        if s_cum[mid] <= sm:
            lo = mid
        else:
            hi = mid
    frac = (sm - s_cum[lo]) / max(1e-9, s_cum[hi] - s_cum[lo])
    p0 = pts[lo]
    p1 = pts[hi % n]
    x = p0[0] + frac * (p1[0] - p0[0])
    y = p0[1] + frac * (p1[1] - p0[1])

    # Central difference for smooth tangent
    def pos_at(s_q: float) -> tuple[float, float]:
        sqm = s_q % total
        a, b = 0, n
        while a + 1 < b:
            m = (a + b) // 2
            if s_cum[m] <= sqm:
                a = m
            else:
                b = m
        f = (sqm - s_cum[a]) / max(1e-9, s_cum[b] - s_cum[a])
        q0, q1 = pts[a], pts[b % n]
        return q0[0] + f * (q1[0] - q0[0]), q0[1] + f * (q1[1] - q0[1])

    q_prev = pos_at(sv - 0.6)
    q_next = pos_at(sv + 0.6)
    dx, dy = q_next[0] - q_prev[0], q_next[1] - q_prev[1]
    L = max(1e-9, math.hypot(dx, dy))
    tx, ty = dx / L, dy / L
    return x, y, tx, ty, -ty, tx


def _build_cones_for_centerline(
    pts: list[tuple[float, float]],
    kappas: list[float],
    width_m: float,
    max_cone_spacing_m: float,
) -> list[dict[str, Any]]:
    """Place orange_large start/finish gate and adaptive blue (left) / yellow (right) cones."""
    s_cum = _polyline_arc_lengths(pts, closed=True)
    total = s_cum[-1]
    n = len(pts)
    half_w = 0.5 * width_m

    cones: list[dict[str, Any]] = []
    cid = 0

    # Two pairs of large orange cones flanking start/finish line at s = 0
    for ds in (-0.6, 0.6):
        x, y, _, _, nx, ny = _sample_closed(pts, s_cum, total, ds)
        for sign in (1.0, -1.0):
            cones.append(
                {
                    "id": cid,
                    "x": round(x + sign * half_w * nx, 3),
                    "y": round(y + sign * half_w * ny, 3),
                    "z": 0.0,
                    "color": "orange_large",
                }
            )
            cid += 1

    # Walk around loop from s = 3.2 m to total - 3.2 m using curvature-adaptive spacing
    # Outer edge arc length scales by (1 + |kappa| * half_w), so shrink centerline ds
    # so the OUTER boundary spacing always stays comfortably <= max_cone_spacing_m.
    s_start = 3.2
    s_end = total - 3.2
    s_positions: list[float] = []
    s_cur = s_start
    while s_cur < s_end - 1.2:
        s_positions.append(s_cur)
        idx = int(round((s_cur / total) * n)) % n
        local_k = max(
            abs(kappas[(idx - 1) % n]),
            abs(kappas[idx]),
            abs(kappas[(idx + 1) % n]),
        )
        # Straight target: ~92% of max_cone_spacing_m; curve target shrinks with curvature
        base_ds = min(max_cone_spacing_m * 0.90, 4.4)
        # Account for outer boundary expansion + denser corner definition
        curve_factor = 1.0 + local_k * (half_w + 3.5)
        ds = max(2.2, min(base_ds, base_ds / curve_factor))
        s_cur += ds
    # Ensure final cone isn't too far from s_end
    if not s_positions or (s_end - s_positions[-1]) > 1.8:
        s_positions.append(s_end)

    for sv in s_positions:
        x, y, _, _, nx, ny = _sample_closed(pts, s_cum, total, sv)
        for sign, color in ((1.0, "blue"), (-1.0, "yellow")):
            cones.append(
                {
                    "id": cid,
                    "x": round(x + sign * half_w * nx, 3),
                    "y": round(y + sign * half_w * ny, 3),
                    "z": 0.0,
                    "color": color,
                }
            )
            cid += 1

    return cones


def _make_candidate_control_points(
    rng: random.Random, difficulty_scale: float = 1.0
) -> list[tuple[float, float]]:
    """Build organic star-like + multi-lobe control polygon for a closed FS circuit."""
    n_ctrl = rng.randint(10, 15)
    base_rx = rng.uniform(36.0, 54.0)
    base_ry = rng.uniform(22.0, 38.0)

    # Low/mid frequency radial harmonics create sweeping turns, chicanes, and hairpins
    a2 = rng.uniform(-0.24, 0.24) * difficulty_scale
    p2 = rng.uniform(0.0, 2.0 * math.pi)
    a3 = rng.uniform(-0.20, 0.20) * difficulty_scale
    p3 = rng.uniform(0.0, 2.0 * math.pi)
    a4 = rng.uniform(-0.14, 0.14) * difficulty_scale
    p4 = rng.uniform(0.0, 2.0 * math.pi)

    ctrl: list[tuple[float, float]] = []
    for i in range(n_ctrl):
        ang = 2.0 * math.pi * i / n_ctrl + rng.uniform(-0.08, 0.08) * difficulty_scale
        mod = (
            1.0
            + a2 * math.cos(2.0 * ang + p2)
            + a3 * math.cos(3.0 * ang + p3)
            + a4 * math.cos(4.0 * ang + p4)
            + rng.uniform(-0.10, 0.10) * difficulty_scale
        )
        mod = max(0.48, min(1.55, mod))
        ctrl.append((base_rx * mod * math.cos(ang), base_ry * mod * math.sin(ang)))
    return ctrl


def _assemble_track_dict(
    pts: list[tuple[float, float]],
    kappas: list[float],
    *,
    name: str,
    discipline: str,
    width_m: float,
    max_cone_spacing_m: float,
    friction_mu: float = 1.2,
) -> dict[str, Any]:
    s_cum = _polyline_arc_lengths(pts, closed=True)
    total = s_cum[-1]
    cones = _build_cones_for_centerline(pts, kappas, width_m, max_cone_spacing_m)

    sx, sy, stx, sty, _, _ = _sample_closed(pts, s_cum, total, total - 6.0)
    half_gate = round(0.5 * width_m + 0.45, 3)

    return {
        "spec_version": "0.1.0",
        "name": name,
        "discipline": discipline,
        "source": "designed",
        "closed_loop": True,
        "surface": {
            "material": "asphalt",
            "friction_mu": float(friction_mu),
            "roughness_iso_class": "B",
            "painted_limit_lines": True,
        },
        "start_pose": {
            "x": round(sx, 3),
            "y": round(sy, 3),
            "yaw": round(math.atan2(sty, stx), 4),
        },
        "timing_lines": [
            {
                "name": "start_finish",
                "role": "start_finish",
                "p1": {"x": 0.0, "y": -half_gate},
                "p2": {"x": 0.0, "y": half_gate},
            }
        ],
        "centerline": [{"x": round(p[0], 3), "y": round(p[1], 3)} for p in pts],
        "cones": cones,
    }


def validate_track(
    track_dict: dict[str, Any],
    *,
    min_width_m: float = 3.0,
    min_radius_m: float = 4.5,
    max_straight_m: float = 80.0,
    min_length_m: float = 200.0,
    max_length_m: float = 500.0,
    max_cone_spacing_m: float = 5.0,
    min_clearance_m: float = 3.0,
) -> dict[str, Any]:
    """Validate a closed-loop Autocross/Trackdrive track dictionary against FSG rules.

    Returns a dict with keys: `valid` (bool), `errors` (list[str]), `warnings` (list[str]),
    and `stats` (dict of measured geometric properties).
    """
    errors: list[str] = []
    warnings: list[str] = []

    required_top = ("spec_version", "name", "discipline", "source", "start_pose", "timing_lines", "cones")
    for k in required_top:
        if k not in track_dict:
            errors.append(f"Missing required field '{k}'")

    cl_raw = track_dict.get("centerline") or []
    cones = track_dict.get("cones") or []
    closed = bool(track_dict.get("closed_loop", False))

    if len(cl_raw) < 10:
        errors.append(f"Centerline has too few points ({len(cl_raw)} < 10)")
        return {"valid": False, "errors": errors, "warnings": warnings, "stats": {}}

    pts = [(float(p["x"]), float(p["y"])) for p in cl_raw]
    s_cum = _polyline_arc_lengths(pts, closed=closed)
    length_m = s_cum[-1]
    if length_m < min_length_m or length_m > max_length_m:
        errors.append(f"Track length {length_m:.1f} m outside [{min_length_m:.1f}, {max_length_m:.1f}] m")

    kappas = _curvatures_closed(pts)
    max_abs_k = max((abs(k) for k in kappas), default=0.0)
    measured_min_radius = (1.0 / max_abs_k) if max_abs_k > 1e-9 else float("inf")
    if measured_min_radius < min_radius_m:
        errors.append(f"Minimum turning radius {measured_min_radius:.2f} m < {min_radius_m:.2f} m")

    measured_max_straight = _max_straight_length(pts, kappas, closed=closed)
    if measured_max_straight > max_straight_m:
        errors.append(f"Maximum straight length {measured_max_straight:.1f} m > {max_straight_m:.1f} m")

    # Cone side orientation, corridor width, and consecutive boundary spacing
    counts: dict[str, int] = {"blue": 0, "yellow": 0, "orange_small": 0, "orange_large": 0}
    blue_pts: list[tuple[float, float]] = []
    yellow_pts: list[tuple[float, float]] = []
    left_half_widths: list[float] = []
    right_half_widths: list[float] = []
    wrong_side_cones = 0

    for c in cones:
        col = str(c.get("color", ""))
        if col in counts:
            counts[col] += 1
        cx, cy = float(c["x"]), float(c["y"])
        dist, seg_idx, (tx, ty) = _point_to_polyline_min_dist(cx, cy, pts, closed=closed)
        p_ref = pts[seg_idx]
        cross = tx * (cy - p_ref[1]) - ty * (cx - p_ref[0])
        if col == "blue":
            blue_pts.append((cx, cy))
            left_half_widths.append(dist)
            if cross <= 0.0:
                wrong_side_cones += 1
        elif col == "yellow":
            yellow_pts.append((cx, cy))
            right_half_widths.append(dist)
            if cross >= 0.0:
                wrong_side_cones += 1

    if counts["blue"] < 4 or counts["yellow"] < 4:
        errors.append(f"Insufficient boundary cones: blue={counts['blue']}, yellow={counts['yellow']}")
    if counts["orange_large"] < 2:
        warnings.append(f"Expected >= 2 orange_large start/finish cones, found {counts['orange_large']}")
    if wrong_side_cones > 0:
        errors.append(f"{wrong_side_cones} blue/yellow cones placed on the wrong side of centerline")

    min_left = min(left_half_widths) if left_half_widths else 0.0
    min_right = min(right_half_widths) if right_half_widths else 0.0
    measured_min_width = min_left + min_right
    if measured_min_width < min_width_m - 0.05:
        errors.append(f"Minimum track width {measured_min_width:.2f} m < {min_width_m:.2f} m")

    # Consecutive boundary cone spacing along blue and yellow edges
    max_spacing = 0.0
    for edge in (blue_pts, yellow_pts):
        for i in range(len(edge) - 1):
            d = math.hypot(edge[i + 1][0] - edge[i][0], edge[i + 1][1] - edge[i][1])
            if d > max_spacing:
                max_spacing = d
    if max_spacing > max_cone_spacing_m + 0.05:
        errors.append(f"Max consecutive cone spacing {max_spacing:.2f} m > {max_cone_spacing_m:.2f} m")

    # Self-intersection & non-adjacent corridor clearance check
    est_width = max(min_width_m, measured_min_width)
    min_arc_sep = max(20.0, 3.0 * est_width)
    has_inter, min_clear = _check_clearance_and_intersections(pts, closed=closed, min_arc_sep_m=min_arc_sep)
    if has_inter:
        errors.append("Centerline self-intersects")
    req_clear = est_width + min_clearance_m
    if min_clear < req_clear:
        errors.append(f"Minimum non-adjacent clearance {min_clear:.2f} m < {req_clear:.2f} m")

    # Verify timing lines exist
    if not track_dict.get("timing_lines"):
        errors.append("Track must define at least one timing line")

    stats = {
        "length_m": round(length_m, 2),
        "min_radius_m": round(measured_min_radius, 2) if math.isfinite(measured_min_radius) else None,
        "max_straight_m": round(measured_max_straight, 2),
        "min_width_m": round(measured_min_width, 2),
        "max_cone_spacing_m": round(max_spacing, 2),
        "min_non_adjacent_clearance_m": round(min_clear, 2) if math.isfinite(min_clear) else None,
        "cone_counts": counts,
    }
    return {
        "valid": len(errors) == 0,
        "errors": errors,
        "warnings": warnings,
        "stats": stats,
    }


def generate_track(
    seed: int = 7,
    discipline: str = "trackdrive",
    *,
    width_m: float = 3.5,
    min_radius_m: float = 5.5,
    max_straight_m: float = 80.0,
    min_length_m: float = 220.0,
    max_length_m: float = 420.0,
    max_cone_spacing_m: float = 4.8,
    min_clearance_m: float = 3.0,
    friction_mu: float = 1.2,
    name: str | None = None,
    max_attempts: int = 120,
) -> dict[str, Any]:
    """Deterministically generate an FSG-valid closed-loop Autocross or Trackdrive track."""
    if discipline not in ("autocross", "trackdrive", "custom"):
        raise ValueError(f"Procedural closed-loop generator supports autocross/trackdrive/custom, got '{discipline}'")
    if width_m < 3.0:
        raise ValueError(f"FSG requires track width >= 3.0 m, got {width_m}")
    if min_length_m < 200.0 or max_length_m > 500.0 or min_length_m >= max_length_m:
        raise ValueError(f"Invalid length bounds [{min_length_m}, {max_length_m}] (must lie within [200, 500])")

    rng = random.Random(int(seed))
    track_name = name or f"procedural-{discipline}-s{int(seed)}"
    # Ensure name matches track.schema.json regex ^[a-z0-9][a-z0-9_-]*$
    track_name = track_name.lower().replace(" ", "-")

    last_errors: list[str] = []
    for attempt in range(max_attempts):
        # Start rich & technical; progressively relax irregularity only if needed
        if attempt < 40:
            diff_scale = 1.0
        elif attempt < 80:
            diff_scale = 0.72
        else:
            diff_scale = 0.42

        ctrl = _make_candidate_control_points(rng, difficulty_scale=diff_scale)
        raw_pts = _eval_periodic_cubic_bspline(ctrl, samples_per_seg=28)

        # Normalize orientation to counter-clockwise (so left normal points inward consistently
        # and signed area is deterministic across seeds, or flip randomly half the time)
        if _signed_area(raw_pts) < 0.0:
            raw_pts.reverse()
        if rng.random() < 0.5:
            raw_pts.reverse()

        # Scale uniformly to a sampled target length in [min_length_m, max_length_m]
        raw_len = _polyline_arc_lengths(raw_pts, closed=True)[-1]
        if raw_len < 1e-3:
            continue
        target_len = rng.uniform(min_length_m + 10.0, max_length_m - 10.0)
        scale = target_len / raw_len
        scaled = [(p[0] * scale, p[1] * scale) for p in raw_pts]

        # Resample to ~1.0 m uniform spacing
        pts, _ = _resample_closed_polyline(scaled, step_m=1.0)
        kappas = _curvatures_closed(pts)
        pts = _align_start_finish(pts, kappas)
        kappas = _curvatures_closed(pts)

        # Quick curvature & straight pre-filter before full cone placement
        max_k = max((abs(k) for k in kappas), default=0.0)
        if max_k > 0.0 and (1.0 / max_k) < min_radius_m:
            continue
        if _max_straight_length(pts, kappas, closed=True) > max_straight_m:
            continue

        cand = _assemble_track_dict(
            pts,
            kappas,
            name=track_name,
            discipline=discipline,
            width_m=width_m,
            max_cone_spacing_m=max_cone_spacing_m,
            friction_mu=friction_mu,
        )
        res = validate_track(
            cand,
            min_width_m=max(3.0, width_m - 0.15),
            min_radius_m=min_radius_m,
            max_straight_m=max_straight_m,
            min_length_m=min_length_m,
            max_length_m=max_length_m,
            max_cone_spacing_m=max(5.0, max_cone_spacing_m),
            min_clearance_m=min_clearance_m,
        )
        if res["valid"]:
            return cand
        last_errors = res["errors"]

    raise RuntimeError(
        f"Failed to generate valid FSG track after {max_attempts} attempts (seed={seed}); last errors: {last_errors}"
    )


def write_track_yaml(track_dict: dict[str, Any], path: Path) -> Path:
    """Serialize a track dictionary to YAML, creating parent directories as needed."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(track_dict, sort_keys=False), encoding="utf-8")
    return path


def _cmd_track_generate(args: argparse.Namespace) -> int:
    track = generate_track(
        seed=args.seed,
        discipline=args.discipline,
        width_m=args.width,
        min_radius_m=args.min_radius,
        max_straight_m=args.max_straight,
        min_length_m=args.min_length,
        max_length_m=args.max_length,
        max_cone_spacing_m=args.max_cone_spacing,
        name=args.name,
    )
    report = validate_track(track)
    out_path = args.out.resolve()
    write_track_yaml(track, out_path)
    st = report["stats"]
    print(f"Generated track: {track['name']} ({track['discipline']})")
    print(
        f"Length: {st['length_m']:.1f} m | Min radius: {st['min_radius_m']:.2f} m | "
        f"Max straight: {st['max_straight_m']:.1f} m | Min width: {st['min_width_m']:.2f} m"
    )
    print(f"Cones:  {st['cone_counts']} (max spacing: {st['max_cone_spacing_m']:.2f} m)")
    print(f"Saved:  {out_path}")
    return 0


def _cmd_track_validate(args: argparse.Namespace) -> int:
    raw = yaml.safe_load(args.track.resolve().read_text(encoding="utf-8"))
    report = validate_track(
        raw,
        min_width_m=args.min_width,
        min_radius_m=args.min_radius,
        max_straight_m=args.max_straight,
        min_length_m=args.min_length,
        max_length_m=args.max_length,
        max_cone_spacing_m=args.max_cone_spacing,
    )
    if args.json:
        print(json.dumps(report, indent=2))
    else:
        status = "VALID" if report["valid"] else "INVALID"
        print(f"Track:  {raw.get('name', args.track.name)} — {status}")
        st = report.get("stats", {})
        if st:
            print(
                f"Stats:  length={st.get('length_m')} m, min_R={st.get('min_radius_m')} m, "
                f"max_straight={st.get('max_straight_m')} m, min_width={st.get('min_width_m')} m, "
                f"max_cone_spacing={st.get('max_cone_spacing_m')} m"
            )
        for w in report["warnings"]:
            print(f"WARN:   {w}")
        for e in report["errors"]:
            print(f"ERROR:  {e}")
    return 0 if report["valid"] else 1


def register_cli(subparsers: argparse._SubParsersAction) -> None:  # type: ignore[type-arg]
    """Register `fsdw track {generate,validate}` subcommands."""
    p_track = subparsers.add_parser("track", help="Procedural FSG track generation and validation")
    t_sub = p_track.add_subparsers(dest="track_cmd", required=True)

    p_gen = t_sub.add_parser("generate", help="Generate a deterministic FSG-valid closed-loop track YAML")
    p_gen.add_argument("--seed", type=int, default=7, help="Deterministic RNG seed")
    p_gen.add_argument(
        "--discipline",
        choices=["trackdrive", "autocross", "custom"],
        default="trackdrive",
        help="Track discipline",
    )
    p_gen.add_argument("--out", type=Path, required=True, help="Output track YAML path")
    p_gen.add_argument("--name", type=str, default=None, help="Optional track name")
    p_gen.add_argument("--width", type=float, default=3.5, help="Track width in meters (>= 3.0)")
    p_gen.add_argument("--min-radius", type=float, default=5.5, help="Minimum centerline turning radius (m)")
    p_gen.add_argument("--max-straight", type=float, default=80.0, help="Maximum straight length (m)")
    p_gen.add_argument("--min-length", type=float, default=220.0, help="Minimum lap length (m)")
    p_gen.add_argument("--max-length", type=float, default=420.0, help="Maximum lap length (m)")
    p_gen.add_argument("--max-cone-spacing", type=float, default=4.8, help="Max cone spacing (m)")
    p_gen.set_defaults(func=_cmd_track_generate)

    p_val = t_sub.add_parser("validate", help="Validate a track YAML against FSG geometric rules")
    p_val.add_argument("track", type=Path, help="Path to track YAML")
    p_val.add_argument("--min-width", type=float, default=3.0)
    p_val.add_argument("--min-radius", type=float, default=4.5)
    p_val.add_argument("--max-straight", type=float, default=80.0)
    p_val.add_argument("--min-length", type=float, default=200.0)
    p_val.add_argument("--max-length", type=float, default=500.0)
    p_val.add_argument("--max-cone-spacing", type=float, default=5.0)
    p_val.add_argument("--json", action="store_true", help="Print JSON validation report")
    p_val.set_defaults(func=_cmd_track_validate)
