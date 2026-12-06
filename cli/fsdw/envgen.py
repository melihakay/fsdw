"""Track-aware Formula Student Driverless (FSD) Hockenheimring environment generator.

Generates authentic, 100% MIT-licensed Formula Student Driverless race venues around
ANY track geometry while enforcing strict FSD rules and LiDAR/camera/Rerun lockstep:
  - NO overhead timing gantry: uses realistic tripod-mounted light barriers inside
    pink chalk keep-out boxes outside the big orange start/finish cones.
  - NO marshals on the track in driverless mode: all people (spectators & officials)
    stand strictly behind the concrete Jersey pit wall and 2 m Heras catch fences.
  - Authentic FSG chalk lines (pink start/finish + keep-out boxes, yellow-green track
    limit lines on Trackdrive/Skidpad/Autocross) plus unrelated tarmac wear/markings
    (tire skid marks, bitumen tar seams, legacy paint, asphalt patches, drain grates).
  - Non-track cones (stacked piles of 8 nested cones, loose upright & knocked spare
    cones, decoy lane in ``hard`` mode) appear in CARLA cameras, C++20 LiDAR, and
    Rerun 3D with full geometry/occlusion, but are ``collidable: False`` and excluded
    from ``cones[]`` so they NEVER trigger cone-hit or collision penalties.
"""

from __future__ import annotations

import copy
import math
import random
from typing import Any

# Physical dimensions (length_x, width_y, height_z, reflectivity, collidable, obs_kind)
# used to build exact 3D C++20 LiDAR OBB proxies matching the CARLA UE 5.8 meshes.
PROP_LIDAR_SPECS: dict[str, tuple[float, float, float, float, bool, str]] = {
    "timing_tripod": (0.48, 0.48, 0.72, 115.0, True, "tripod"),
    "pit_wall": (4.00, 0.62, 1.10, 105.0, True, "wall"),
    "led_board": (2.60, 0.38, 1.45, 95.0, True, "barrier"),
    "tecpro_barrier": (4.00, 0.55, 0.90, 135.0, True, "barrier"),
    "tire_barrier": (0.55, 2.00, 0.85, 120.0, True, "barrier"),
    "heras_fence": (3.50, 0.28, 2.05, 85.0, True, "fence"),
    "hay_bale": (1.80, 0.75, 0.65, 100.0, True, "barrier"),
    "tent": (3.00, 3.00, 2.68, 125.0, True, "tent"),
    "grandstand": (18.00, 8.50, 6.80, 110.0, True, "grandstand"),
    "shipping_container_blue": (6.00, 2.44, 2.59, 125.0, True, "container"),
    "shipping_container_orange": (6.00, 2.44, 2.59, 130.0, True, "container"),
    "floodlight_mast": (0.75, 0.75, 16.00, 115.0, True, "mast"),
    "paddock_van": (5.90, 2.10, 2.55, 130.0, True, "vehicle"),
    "paddock_ambulance": (6.10, 2.20, 2.75, 150.0, True, "vehicle"),
    "spectator": (0.55, 0.55, 1.75, 72.0, True, "spectator"),
    "tree_pine": (2.60, 2.60, 11.50, 48.0, True, "tree"),
    "tree_maple": (3.20, 3.20, 9.50, 52.0, True, "tree"),
    "tree_cypress": (1.90, 1.90, 8.50, 50.0, True, "tree"),
    "bush": (1.80, 1.80, 1.50, 45.0, True, "bush"),
    # Non-track cones: visible in LiDAR with realistic retro-reflective cone intensity,
    # collidable=False so they NEVER trigger DOO cone-hit or ObstacleCollision penalties!
    "cone_stack_blue": (0.24, 0.24, 0.85, 185.0, False, "cone_stack"),
    "cone_stack_yellow": (0.24, 0.24, 0.85, 200.0, False, "cone_stack"),
    "cone_stack_orange": (0.24, 0.24, 0.85, 210.0, False, "cone_stack"),
    "cone_spare_upright": (0.23, 0.23, 0.325, 185.0, False, "cone_spare"),
    "cone_spare_knocked": (0.33, 0.23, 0.14, 165.0, False, "cone_spare"),
}


def _track_points(track_raw: dict[str, Any]) -> list[tuple[float, float]]:
    pts: list[tuple[float, float]] = []
    for c in track_raw.get("cones", []):
        pts.append((float(c["x"]), float(c["y"])))
    for p in track_raw.get("centerline", []):
        pts.append((float(p["x"]), float(p["y"])))
    sp = track_raw.get("start_pose")
    if sp:
        pts.append((float(sp["x"]), float(sp["y"])))
    return pts or [(0.0, 0.0)]


def _min_dist(x: float, y: float, pts: list[tuple[float, float]]) -> float:
    best = 1e18
    for px, py in pts:
        d2 = (x - px) * (x - px) + (y - py) * (y - py)
        if d2 < best:
            best = d2
    return math.sqrt(best)


def _chain_boundary_cones(
    cones: list[dict[str, Any]],
    color: str,
    max_step_m: float = 6.5,
) -> list[tuple[tuple[float, float], tuple[float, float]]]:
    """Connect consecutive track boundary cones of one color into chalk-line segments."""
    pts = [(float(c["x"]), float(c["y"])) for c in cones if str(c.get("color")) == color]
    if len(pts) < 2:
        return []
    # Track cones are generally ordered along the loop; connect adjacent ordered cones
    # when within max_step_m, plus close the loop if ends are close.
    segs: list[tuple[tuple[float, float], tuple[float, float]]] = []
    for i in range(len(pts) - 1):
        d = math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
        if 0.3 <= d <= max_step_m:
            segs.append((pts[i], pts[i + 1]))
    d_close = math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1])
    if len(pts) > 6 and 0.3 <= d_close <= max_step_m:
        segs.append((pts[-1], pts[0]))
    return segs


def _append_chalk_segments(
    marks: list[dict[str, Any]],
    p0: tuple[float, float],
    p1: tuple[float, float],
    *,
    kind: str = "chalk_limit",
    seg_len: float = 4.2,
) -> None:
    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    dist = math.hypot(dx, dy)
    if dist < 0.25:
        return
    yaw = math.atan2(dy, dx)
    mx = 0.5 * (p0[0] + p1[0])
    my = 0.5 * (p0[1] + p1[1])
    if dist <= 1.2:
        marks.append({"kind": kind, "x": round(mx, 3), "y": round(my, 3), "yaw": round(yaw, 4), "length_x": 0.65, "width_y": 0.08})
        return
    if dist <= 2.6:
        marks.append({"kind": kind, "x": round(mx, 3), "y": round(my, 3), "yaw": round(yaw, 4), "length_x": 2.15, "width_y": 0.08})
        return
    if dist <= 5.2:
        marks.append({"kind": kind, "x": round(mx, 3), "y": round(my, 3), "yaw": round(yaw, 4), "length_x": 4.35, "width_y": 0.08})
        return
    # Split long spans into two 4.35 m segments
    ux, uy = dx / dist, dy / dist
    for frac in (0.28, 0.72):
        marks.append(
            {
                "kind": kind,
                "x": round(p0[0] + ux * dist * frac, 3),
                "y": round(p0[1] + uy * dist * frac, 3),
                "yaw": round(yaw, 4),
                "length_x": 4.35,
                "width_y": 0.08,
            }
        )


def build_race_environment(
    track_raw: dict[str, Any],
    *,
    venue: str = "hockenheim_fsg",
    difficulty: str = "easy",
    seed: int = 42,
    chalk_lines: bool = True,
    unrelated_ground_marks: bool = True,
) -> dict[str, Any]:
    """Return a deep-copied track dict enriched with Hockenheimring FSD environment,
    chalk lines, unrelated ground marks, non-track cones, and LiDAR-synced obstacles.
    """
    out = copy.deepcopy(track_raw)
    venue_norm = str(venue or "hockenheim_fsg").strip().lower()
    diff_norm = str(difficulty or "easy").strip().lower()
    if diff_norm not in ("easy", "hard"):
        raise ValueError(f"Unknown environment difficulty '{difficulty}'. Use 'easy' or 'hard'.")
    if venue_norm not in ("hockenheim_fsg", "clean"):
        raise ValueError(f"Unknown venue preset '{venue}'. Use 'hockenheim_fsg' or 'clean'.")

    existing_env = out.get("environment")
    if (
        isinstance(existing_env, dict)
        and existing_env.get("venue") == venue_norm
        and existing_env.get("difficulty") == diff_norm
        and bool(existing_env.get("chalk_lines", True)) == bool(chalk_lines)
        and bool(existing_env.get("unrelated_ground_marks", True)) == bool(unrelated_ground_marks)
        and (venue_norm == "clean" or len(out.get("clutter", [])) > 0)
    ):
        return out

    out["environment"] = {
        "venue": venue_norm,
        "difficulty": diff_norm,
        "seed": int(seed),
        "chalk_lines": bool(chalk_lines),
        "unrelated_ground_marks": bool(unrelated_ground_marks),
    }

    if venue_norm == "clean":
        return out

    rng = random.Random(int(seed) + (101 if diff_norm == "hard" else 0))
    track_pts = _track_points(out)
    xs = [p[0] for p in track_pts]
    ys = [p[1] for p in track_pts]
    xmin, xmax = min(xs), max(xs)
    ymin, ymax = min(ys), max(ys)
    cx_mid = 0.5 * (xmin + xmax)
    cy_mid = 0.5 * (ymin + ymax)

    # Preserve any hand-authored clutter/obstacles/ground_marks already in track_raw
    clutter: list[dict[str, Any]] = [
        c for c in out.get("clutter", []) if str(c.get("kind")) not in ("timing_gate", "marshal")
    ]
    obstacles: list[dict[str, Any]] = list(out.get("obstacles", []))
    ground_marks: list[dict[str, Any]] = list(out.get("ground_marks", []))
    next_obs_id = max((int(o.get("id", -1)) for o in obstacles), default=-1) + 1

    def add_prop(
        kind: str,
        x: float,
        y: float,
        yaw: float,
        *,
        z: float = 0.0,
        roll: float = 0.0,
        pitch: float = 0.0,
        color: str | None = None,
        min_track_clearance_m: float = 0.0,
        name_prefix: str = "env",
    ) -> bool:
        nonlocal next_obs_id
        if min_track_clearance_m > 0.0 and _min_dist(x, y, track_pts) < min_track_clearance_m:
            return False
        item: dict[str, Any] = {
            "kind": kind,
            "x": round(float(x), 3),
            "y": round(float(y), 3),
            "yaw": round(float(yaw), 4),
        }
        if abs(z) > 1e-4:
            item["z"] = round(float(z), 3)
        if abs(roll) > 1e-4:
            item["roll"] = round(float(roll), 4)
        if abs(pitch) > 1e-4:
            item["pitch"] = round(float(pitch), 4)
        if color is not None:
            item["color"] = color
        clutter.append(item)

        spec = PROP_LIDAR_SPECS.get(kind)
        if spec is not None:
            lx, wy, hz, refl, collidable, obs_kind = spec
            obstacles.append(
                {
                    "id": next_obs_id,
                    "name": f"{name_prefix}_{kind}_{next_obs_id}",
                    "kind": obs_kind,
                    "x": round(float(x), 3),
                    "y": round(float(y), 3),
                    "z": round(float(z), 3),
                    "yaw": round(float(yaw), 4),
                    "length_x": lx,
                    "width_y": wy,
                    "height_z": hz,
                    "reflectivity": refl,
                    "collidable": collidable,
                    "render_in_carla": False,
                }
            )
            next_obs_id += 1
        return True

    # =========================================================================
    # ZONE 0 & 1: FSG Start/Finish Timekeeping Tripods + Chalk Lines (NO GANTRY)
    # =========================================================================
    discipline = str(out.get("discipline", "trackdrive")).lower()
    timing_lines = out.get("timing_lines", [])
    start_x_ref = float(out.get("start_pose", {}).get("x", cx_mid))

    for tl_idx, tl in enumerate(timing_lines):
        role = str(tl.get("role", ""))
        if role not in ("start", "finish", "start_finish"):
            continue
        p1 = (float(tl["p1"]["x"]), float(tl["p1"]["y"]))
        p2 = (float(tl["p2"]["x"]), float(tl["p2"]["y"]))
        dx, dy = p2[0] - p1[0], p2[1] - p1[1]
        span = max(1e-3, math.hypot(dx, dy))
        ux, uy = dx / span, dy / span
        line_yaw = math.atan2(dy, dx)
        mx, my = 0.5 * (p1[0] + p2[0]), 0.5 * (p1[1] + p2[1])
        if tl_idx == 0:
            start_x_ref = mx

        # Pink/red chalk timing line across the start/finish gate
        if chalk_lines:
            ground_marks.append(
                {
                    "kind": "chalk_timing",
                    "x": round(mx, 3),
                    "y": round(my, 3),
                    "yaw": round(line_yaw, 4),
                    "length_x": round(max(3.8, span + 0.4), 2),
                    "width_y": 0.14,
                }
            )

        # Two tripod light barriers (emitter & reflector) 1.75 m outside p1 and p2
        for side_sign, anchor in ((-1.0, p1), (+1.0, p2)):
            tx = anchor[0] + side_sign * ux * 1.75
            ty = anchor[1] + side_sign * uy * 1.75
            add_prop(
                "timing_tripod",
                tx,
                ty,
                line_yaw + (0.0 if side_sign < 0 else math.pi),
                name_prefix="tk",
            )
            if chalk_lines:
                ground_marks.append(
                    {
                        "kind": "chalk_keepout",
                        "x": round(tx, 3),
                        "y": round(ty, 3),
                        "yaw": round(line_yaw, 4),
                        "length_x": 1.24,
                        "width_y": 1.24,
                    }
                )
            # 1 protective non-track orange cone right outside the tripod (FSG rulebook!)
            px = anchor[0] + side_sign * ux * 2.45
            py = anchor[1] + side_sign * uy * 2.45
            add_prop(
                "cone_spare_upright",
                px,
                py,
                rng.uniform(0.0, 2.0 * math.pi),
                color="orange_small",
                min_track_clearance_m=1.6,
                name_prefix="tk_guard",
            )

    # Track-limit chalk lines along blue & yellow borders (Trackdrive, Skidpad, Autocross, Custom)
    # Per FSG rules: NO track-limit chalk lines on Acceleration or EBS Test.
    if chalk_lines and discipline not in ("acceleration", "ebs_test"):
        for col_name in ("blue", "yellow"):
            for s0, s1 in _chain_boundary_cones(out.get("cones", []), col_name, max_step_m=6.5):
                _append_chalk_segments(ground_marks, s0, s1, kind="chalk_limit", seg_len=2.0)

    # =========================================================================
    # ZONE 0b: Unrelated Ground Markings (Real Multi-Use Hockenheimring Wear)
    # =========================================================================
    if unrelated_ground_marks:
        cl_pts = out.get("centerline", [])
        # Tire rubber skid/braking streaks along parts of the track
        n_skids = 6 if diff_norm == "easy" else 14
        if len(cl_pts) >= 4:
            step = max(1, len(cl_pts) // max(1, n_skids))
            for idx in range(1, len(cl_pts) - 1, step):
                if len([m for m in ground_marks if m["kind"] == "skid_mark"]) >= n_skids:
                    break
                p_prev = cl_pts[idx - 1]
                p_curr = cl_pts[idx]
                p_next = cl_pts[idx + 1]
                ang = math.atan2(float(p_next["y"]) - float(p_prev["y"]), float(p_next["x"]) - float(p_prev["x"]))
                lat = rng.uniform(-0.45, 0.45)
                ground_marks.append(
                    {
                        "kind": "skid_mark",
                        "x": round(float(p_curr["x"]) - math.sin(ang) * lat, 3),
                        "y": round(float(p_curr["y"]) + math.cos(ang) * lat, 3),
                        "yaw": round(ang + rng.uniform(-0.12, 0.12), 4),
                        "length_x": 5.0,
                        "width_y": 1.35,
                    }
                )

        # Bitumen / tar crack-sealing seams across the pad
        n_tars = 4 if diff_norm == "easy" else 12
        for _ in range(n_tars):
            ground_marks.append(
                {
                    "kind": "tar_seam",
                    "x": round(rng.uniform(xmin - 6.0, xmax + 6.0), 2),
                    "y": round(rng.uniform(ymin - 6.0, ymax + 6.0), 2),
                    "yaw": round(rng.uniform(0.0, math.pi), 4),
                    "length_x": 4.8,
                    "width_y": 0.25,
                }
            )

        # Faded legacy paddock/parking lines
        n_legacy = 3 if diff_norm == "easy" else 12
        for i in range(n_legacy):
            if diff_norm == "easy":
                # Keep legacy lines mostly near the outer paddock edge in easy mode
                lx = rng.uniform(xmin - 4.0, xmax + 4.0)
                ly = ymin - rng.uniform(5.0, 10.0)
                lyaw = 0.0 if i % 2 == 0 else 0.5 * math.pi
            else:
                # In hard mode, old multi-use circuit/parking lines cross through the track area too
                lx = rng.uniform(xmin - 4.0, xmax + 4.0)
                ly = rng.uniform(ymin - 8.0, ymax + 4.0)
                lyaw = rng.choice([0.0, 0.5 * math.pi, 0.25 * math.pi, -0.35])
            ground_marks.append(
                {
                    "kind": "legacy_line",
                    "x": round(lx, 2),
                    "y": round(ly, 2),
                    "yaw": round(lyaw, 4),
                    "length_x": 4.0,
                    "width_y": 0.13,
                }
            )

        if diff_norm == "hard":
            # Fresh darker rectangular asphalt repair patches
            for _ in range(7):
                ground_marks.append(
                    {
                        "kind": "asphalt_patch",
                        "x": round(rng.uniform(xmin - 4.0, xmax + 4.0), 2),
                        "y": round(rng.uniform(ymin - 4.0, ymax + 4.0), 2),
                        "yaw": round(rng.choice([0.0, 0.5 * math.pi]), 4),
                        "length_x": 4.0,
                        "width_y": 2.6,
                    }
                )
            # Old overlapping chalk lines from a previous day's skidpad/event
            for _ in range(8):
                ground_marks.append(
                    {
                        "kind": "legacy_chalk",
                        "x": round(rng.uniform(xmin, xmax), 2),
                        "y": round(rng.uniform(ymin, ymax), 2),
                        "yaw": round(rng.uniform(0.0, math.pi), 4),
                        "length_x": 2.0,
                        "width_y": 0.08,
                    }
                )
            # Flush cast-iron drainage grates embedded in tarmac
            for _ in range(6):
                ground_marks.append(
                    {
                        "kind": "drain_grate",
                        "x": round(rng.uniform(xmin - 5.0, xmax + 5.0), 2),
                        "y": round(rng.uniform(ymin - 5.0, ymax + 5.0), 2),
                        "yaw": 0.0,
                        "length_x": 0.65,
                        "width_y": 0.65,
                    }
                )

    # =========================================================================
    # ZONE 2: Hockenheimring Perimeter Pit Wall, Barriers, Catch Fences & Bales
    # =========================================================================
    # Keep perimeter safely inside the 400x400 m tarmac pad ([-190, +190])
    pad_pit = 13.0
    pad_outer = 14.5
    x_west = max(-175.0, xmin - pad_outer)
    x_east = min(+175.0, xmax + pad_outer)
    y_south = max(-165.0, ymin - pad_pit)  # Paddock / Pit-Wall / Grandstand side
    y_north = min(+175.0, ymax + pad_outer)

    # South side: Continuous Concrete Jersey Pit Wall + Heras Catch Fence directly behind
    wall_step = 4.05
    n_wall = max(4, int((x_east - x_west) // wall_step))
    for i in range(n_wall + 1):
        wx = x_west + i * wall_step
        if wx > x_east:
            break
        add_prop("pit_wall", wx, y_south, 0.0, min_track_clearance_m=5.0, name_prefix="pitwall")
        # Wrapped blue safety hay bales along trackside base of alternating pit wall blocks
        if i % 3 == 0:
            add_prop("hay_bale", wx, y_south + 0.72, 0.0, min_track_clearance_m=4.5, name_prefix="bale")

    # Wall-mounted digital LED Lap Board mounted cleanly ON TOP of the concrete pit wall near start/finish x
    led_x = max(x_west + 6.0, min(x_east - 6.0, start_x_ref))
    add_prop("led_board", led_x, y_south, 0.0, z=0.88, min_track_clearance_m=5.0, name_prefix="timing")

    # Continuous 2.0 m Galvanized Heras Catch Fence behind the pit wall (separates spectators!)
    fence_step = 3.60
    n_fence = max(4, int((x_east - x_west) // fence_step))
    for i in range(n_fence + 1):
        fx = x_west + i * fence_step
        if fx > x_east:
            break
        add_prop("heras_fence", fx, y_south - 1.35, 0.0, min_track_clearance_m=6.0, name_prefix="fence_s")

    # North side: Alternating Tecpro red/white barriers & Heras fence segments
    north_step = 8.2
    x_cur = x_west + 2.0
    idx_n = 0
    while x_cur <= x_east - 2.0:
        if idx_n % 2 == 0:
            add_prop("tecpro_barrier", x_cur, y_north, math.pi, min_track_clearance_m=6.0, name_prefix="tecpro_n")
        else:
            add_prop("heras_fence", x_cur, y_north + 0.5, math.pi, min_track_clearance_m=6.0, name_prefix="fence_n")
        x_cur += north_step
        idx_n += 1

    # West & East runoff sides: Tecpro barriers + tire-wall stacks
    side_step = 8.5
    for side_x, yaw_bar, tag in ((x_west, 0.5 * math.pi, "w"), (x_east, -0.5 * math.pi, "e")):
        y_cur = y_south + 4.5
        idx_s = 0
        while y_cur <= y_north - 4.0:
            if idx_s % 2 == 0:
                add_prop("tecpro_barrier", side_x, y_cur, yaw_bar, min_track_clearance_m=6.0, name_prefix=f"tecpro_{tag}")
            else:
                add_prop("tire_barrier", side_x, y_cur, yaw_bar + 0.5 * math.pi, min_track_clearance_m=6.0, name_prefix=f"tire_{tag}")
            y_cur += side_step
            idx_s += 1

    # =========================================================================
    # ZONE 3: Paddock, Spectators STRICTLY BEHIND PIT WALL & FENCE (NO ON-TRACK MARSHALS!)
    # =========================================================================
    # Spectators in small natural clusters behind the South Heras fence (y < y_south - 2.4)
    n_spectators = 14 if diff_norm == "easy" else 22
    for i in range(n_spectators):
        # Cluster around 3-4 viewing pockets along the fence
        cluster_x = x_west + ((i % 4) + 0.5) * ((x_east - x_west) / 4.0)
        sx = cluster_x + rng.uniform(-4.5, 4.5)
        sx = max(x_west + 2.0, min(x_east - 2.0, sx))
        sy = y_south - rng.uniform(2.4, 4.8)
        # Facing roughly +Y (toward the track)
        syaw = 0.5 * math.pi + rng.uniform(-0.45, 0.45)
        add_prop("spectator", sx, sy, syaw, min_track_clearance_m=10.0, name_prefix="spec")

    # Paddock row behind spectator walkway (y = y_south - 9.5 m): EZ-UP tents + parked van + ambulance
    tent_xs = [
        x_west + 10.0 + k * 14.0
        for k in range(max(3, min(6, int((x_east - x_west - 16.0) // 14.0) + 1)))
    ]
    for k, tx in enumerate(tent_xs):
        if tx > x_east - 8.0:
            break
        add_prop("tent", tx, y_south - 9.5, 0.0, min_track_clearance_m=12.0, name_prefix="paddock")

    # Parked support vehicles strictly outside the pit wall & fence
    van_x = max(x_west + 6.0, min(x_east - 6.0, x_west + 5.5))
    add_prop("paddock_van", van_x, y_south - 6.2, 0.08, min_track_clearance_m=12.0, name_prefix="paddock")
    amb_x = max(x_west + 14.0, min(x_east - 6.0, x_east - 6.5))
    add_prop("paddock_ambulance", amb_x, y_south - 6.5, math.pi - 0.12, min_track_clearance_m=12.0, name_prefix="safety")

    # Concrete bleacher grandstand behind the paddock tents facing +Y toward the track
    # (Grandstand local -Y is its front, so yaw=pi faces +Y toward the track!)
    gs_y = y_south - 19.5
    add_prop("grandstand", cx_mid, gs_y, math.pi, min_track_clearance_m=18.0, name_prefix="motodrom")
    if (x_east - x_west) > 65.0:
        add_prop("grandstand", cx_mid - 22.0, gs_y, math.pi, min_track_clearance_m=18.0, name_prefix="motodrom")
        add_prop("grandstand", cx_mid + 22.0, gs_y, math.pi, min_track_clearance_m=18.0, name_prefix="motodrom")

    # In hard mode, add blue & orange ISO shipping containers (classic FSOCO color distractors)
    if diff_norm == "hard":
        add_prop("shipping_container_blue", x_west + 12.0, y_north + 4.8, 0.05, min_track_clearance_m=12.0, name_prefix="distractor")
        add_prop("shipping_container_orange", x_east - 12.0, y_north + 4.8, -0.08, min_track_clearance_m=12.0, name_prefix="distractor")
        add_prop("shipping_container_blue", x_east + 5.5, cy_mid, 0.5 * math.pi, min_track_clearance_m=12.0, name_prefix="distractor")

    # =========================================================================
    # EXTRA & STACKED NON-TRACK CONES (LiDAR-Visible, ZERO Hit Penalties!)
    # =========================================================================
    stack_kinds = ["cone_stack_blue", "cone_stack_yellow", "cone_stack_orange"]
    # Easy mode: neat spare-cone stacks staged along the inner face of the pit wall & barriers
    easy_stack_spots = [
        (x_west + 6.0, y_south + 1.5),
        (cx_mid - 8.0, y_south + 1.4),
        (cx_mid + 12.0, y_south + 1.5),
        (x_east - 6.0, y_south + 1.4),
        (x_west + 1.8, cy_mid),
        (x_east - 1.8, cy_mid),
    ]
    for idx, (sx, sy) in enumerate(easy_stack_spots):
        add_prop(
            stack_kinds[idx % 3],
            sx,
            sy,
            rng.uniform(0.0, 2.0 * math.pi),
            min_track_clearance_m=5.5,
            name_prefix="nontrack",
        )
        # 1 upright loose spare cone sitting right beside some stacks
        if idx % 2 == 0:
            add_prop(
                "cone_spare_upright",
                sx + rng.uniform(0.45, 0.85),
                sy + rng.uniform(-0.35, 0.35),
                rng.uniform(0.0, 2.0 * math.pi),
                color=["blue", "yellow", "orange_small"][idx % 3],
                min_track_clearance_m=5.0,
                name_prefix="nontrack",
            )

    if diff_norm == "hard":
        # Closer non-track stacks & knocked-over sideways spare cones (3.8-7.5 m off-track)
        attempts = 0
        placed_loose = 0
        while placed_loose < 10 and attempts < 140:
            attempts += 1
            rx = rng.uniform(x_west + 2.5, x_east - 2.5)
            ry = rng.uniform(y_south + 2.5, y_north - 2.5)
            d_tr = _min_dist(rx, ry, track_pts)
            if 3.8 <= d_tr <= 7.5:
                if placed_loose % 3 == 0:
                    ok = add_prop(
                        stack_kinds[placed_loose % 3],
                        rx,
                        ry,
                        rng.uniform(0.0, 2.0 * math.pi),
                        min_track_clearance_m=3.8,
                        name_prefix="nontrack_hard",
                    )
                else:
                    # Knocked sideways non-track cone lying flat on asphalt
                    ok = add_prop(
                        "cone_spare_knocked",
                        rx,
                        ry,
                        rng.uniform(0.0, 2.0 * math.pi),
                        z=0.11,
                        pitch=1.48,
                        color=["blue", "yellow", "orange_small"][placed_loose % 3],
                        min_track_clearance_m=3.8,
                        name_prefix="nontrack_hard",
                    )
                if ok:
                    placed_loose += 1

        # Adjacent unused "decoy" cone lane (like an adjacent skidpad/accel lane on the pad)
        decoy_y = y_north - 2.8
        for k in range(10):
            dx_cone = x_west + 12.0 + k * 4.5
            if dx_cone > x_east - 10.0:
                break
            add_prop(
                "cone_spare_upright",
                dx_cone,
                decoy_y,
                rng.uniform(0.0, 2.0 * math.pi),
                color="blue" if k % 2 == 0 else "yellow",
                min_track_clearance_m=6.5,
                name_prefix="nontrack_decoy",
            )

    # =========================================================================
    # ZONE 4: Hockenheimring Hardtwald European Forest Treeline & Floodlight Masts
    # =========================================================================
    # 4 tall stadium floodlight masts around the circuit perimeter
    for mx, my, myaw in (
        (x_west - 6.0, y_north + 6.0, -0.75 * math.pi),
        (x_east + 6.0, y_north + 6.0, -0.25 * math.pi),
        (x_west - 6.0, y_south - 14.0, 0.25 * math.pi),
        (x_east + 6.0, y_south - 14.0, 0.75 * math.pi),
    ):
        add_prop("floodlight_mast", mx, my, myaw, min_track_clearance_m=15.0, name_prefix="stadium")

    # European pine, maple, cypress trees & bushes framing all 4 sides beyond the perimeter
    tree_types = ["tree_pine", "tree_maple", "tree_pine", "tree_cypress", "tree_maple"]
    tree_ring_x0 = x_west - 18.0
    tree_ring_x1 = x_east + 18.0
    tree_ring_y0 = y_south - 32.0
    tree_ring_y1 = y_north + 16.0

    # North & South forest edges (2 staggered depth rows for rich skyline without high actor count)
    t_idx = 0
    for edge_y, depth_sign in ((tree_ring_y1, +1.0), (tree_ring_y0, -1.0)):
        tx = tree_ring_x0 - 12.0
        while tx <= tree_ring_x1 + 12.0:
            jitter_x = rng.uniform(-3.0, 3.0)
            depth = rng.uniform(0.0, 14.0) * depth_sign
            add_prop(
                tree_types[t_idx % len(tree_types)],
                tx + jitter_x,
                edge_y + depth,
                rng.uniform(0.0, 2.0 * math.pi),
                min_track_clearance_m=22.0,
                name_prefix="forest",
            )
            if t_idx % 2 == 0:
                add_prop(
                    "bush",
                    tx + rng.uniform(-4.0, 4.0),
                    edge_y - depth_sign * 4.5,
                    rng.uniform(0.0, 2.0 * math.pi),
                    min_track_clearance_m=18.0,
                    name_prefix="foliage",
                )
            tx += 16.0
            t_idx += 1

    # West & East forest edges
    for edge_x, depth_sign in ((tree_ring_x0, -1.0), (tree_ring_x1, +1.0)):
        ty = tree_ring_y0 + 12.0
        while ty <= tree_ring_y1 - 8.0:
            add_prop(
                tree_types[t_idx % len(tree_types)],
                edge_x + rng.uniform(0.0, 14.0) * depth_sign,
                ty + rng.uniform(-3.0, 3.0),
                rng.uniform(0.0, 2.0 * math.pi),
                min_track_clearance_m=22.0,
                name_prefix="forest",
            )
            ty += 18.0
            t_idx += 1

    out["clutter"] = clutter
    out["obstacles"] = obstacles
    out["ground_marks"] = ground_marks
    return out
