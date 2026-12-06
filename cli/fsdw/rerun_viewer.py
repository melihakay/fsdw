"""Rerun 3D visualization exporter, live gRPC streamer, and self-hosted web viewer helper.

Supports both:
  - Offline export (`fsdw view` / `fsdw ui` lazy `/runs/{id}/run.rrd`): converts any run
    directory (`run.mcap` + `metadata.json`) into a rich 3D `.rrd` recording.
  - Live streaming (`fsdw run --live-rerun`): streams 3D track, 6-DOF vehicle, raw LiDAR
    point clouds, TP/FP/FN cone detections, planned path, and telemetry over gRPC directly
    to a running Rerun web viewer (`rerun+http://<host>:9876/proxy`).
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

from fsdw.mcap_reader import McapReader
from fsdw.metrics import hungarian_assignment
from fsdw.runner import REPO_ROOT


_CONE_COLORS_RGB: dict[str, tuple[list[int], list[float]]] = {
    "blue": ([37, 99, 235], [0.114, 0.114, 0.1625]),
    "yellow": ([234, 179, 8], [0.114, 0.114, 0.1625]),
    "orange_small": ([249, 115, 22], [0.114, 0.114, 0.1625]),
    "orange_large": ([220, 38, 38], [0.1425, 0.1425, 0.2525]),
}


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


def _find_track_yaml(track_name: str, run_dir: Path | None = None) -> dict[str, Any] | None:
    if run_dir is not None:
        for base in (run_dir, run_dir.parent):
            for local_name in ("track.yaml", "twin_track.yaml"):
                local_p = base / local_name
                if local_p.exists():
                    try:
                        return yaml.safe_load(local_p.read_text(encoding="utf-8"))
                    except Exception:
                        pass
    for search_dir, pattern in (
        (REPO_ROOT / "tracks", "*.yaml"),
        (REPO_ROOT / "spec/examples", "track_*.yaml"),
    ):
        if not search_dir.exists():
            continue
        for p in sorted(search_dir.glob(pattern)):
            try:
                raw = yaml.safe_load(p.read_text(encoding="utf-8"))
                if isinstance(raw, dict) and raw.get("name") == track_name:
                    return raw
            except Exception:
                continue
    return None


def default_fsdw_blueprint(
    default_camera: str = "vehicle",
    camera_names: list[str] | None = None,
) -> Any:
    """Standard Formula Student multi-panel Rerun Blueprint with optional synced stereo camera views."""
    import rerun.blueprint as rrb

    vehicle_view = rrb.Spatial3DView(
        name="3D Vehicle (Follow)",
        origin="/world/vehicle",
        contents=["/world/**"],
        eye_controls=rrb.EyeControls3D(
            position=[-6.5, 0.0, 3.2],
            look_target=[6.0, 0.0, 0.5],
            eye_up=[0.0, 0.0, 1.0],
        ),
    )
    world_view = rrb.Spatial3DView(
        name="3D World (Fixed)",
        origin="/world",
        contents=["/world/**"],
    )
    active_tab = 0 if default_camera == "vehicle" else 1
    tabs_3d = rrb.Tabs(
        vehicle_view,
        world_view,
        active_tab=active_tab,
        name="3D View",
    )

    if camera_names:
        cam_views = [
            rrb.Spatial2DView(
                name=cname.replace("camera_front_", "Stereo ").title(),
                origin=f"/sensors/{cname}",
            )
            for cname in camera_names
        ]
        left_panel: Any = rrb.Vertical(
            tabs_3d,
            rrb.Horizontal(*cam_views),
            row_shares=[3, 2],
        )
    else:
        left_panel = tabs_3d

    return rrb.Blueprint(
        rrb.Horizontal(
            left_panel,
            rrb.Vertical(
                rrb.TimeSeriesView(name="Speed & Accel", origin="/telemetry/motion"),
                rrb.TimeSeriesView(name="Steering & Yaw Rate", origin="/telemetry/lateral"),
                rrb.TimeSeriesView(name="Wheel Speeds (rad/s)", origin="/telemetry/wheels"),
                rrb.TextLogView(name="Race Events", origin="/race/events"),
                row_shares=[2, 2, 2, 1],
            ),
            column_shares=[3, 2],
        ),
        collapse_panels=True,
    )


def _match_detections_world(
    det_local: list[dict[str, Any]],
    gt_world: list[dict[str, Any]],
    pose_x: float,
    pose_y: float,
    pose_yaw: float,
    gate_m: float = 1.0,
    fov_range_m: float = 20.0,
) -> tuple[list[list[float]], list[list[float]], list[list[float]], list[list[list[float]]]]:
    """Transform base_link detections to world frame and classify TP / FP / FN via Hungarian match."""
    cos_y, sin_y = math.cos(pose_yaw), math.sin(pose_yaw)
    det_world: list[dict[str, Any]] = []
    for d in det_local:
        lx, ly = float(d["x"]), float(d["y"])
        wx = pose_x + lx * cos_y - ly * sin_y
        wy = pose_y + lx * sin_y + ly * cos_y
        det_world.append({"x": wx, "y": wy, "color": str(d.get("color", "unknown"))})

    # Visible GT cones ahead of vehicle within FOV range
    inv_cos, inv_sin = math.cos(-pose_yaw), math.sin(-pose_yaw)
    gt_visible: list[dict[str, Any]] = []
    for g in gt_world:
        dx, dy = float(g["x"]) - pose_x, float(g["y"]) - pose_y
        lx = dx * inv_cos - dy * inv_sin
        ly = dx * inv_sin + dy * inv_cos
        if lx >= 0.0 and math.hypot(lx, ly) <= fov_range_m:
            gt_visible.append(g)

    tp_pts: list[list[float]] = []
    fp_pts: list[list[float]] = []
    fn_pts: list[list[float]] = []
    match_lines: list[list[list[float]]] = []

    if not det_world and not gt_visible:
        return tp_pts, fp_pts, fn_pts, match_lines

    if not det_world:
        for g in gt_visible:
            fn_pts.append([float(g["x"]), float(g["y"]), 0.42])
        return tp_pts, fp_pts, fn_pts, match_lines

    if not gt_visible:
        for d in det_world:
            fp_pts.append([d["x"], d["y"], 0.45])
        return tp_pts, fp_pts, fn_pts, match_lines

    cost = [
        [math.hypot(d["x"] - float(g["x"]), d["y"] - float(g["y"])) for g in gt_visible]
        for d in det_world
    ]
    pairs = hungarian_assignment(cost)
    matched_d: set[int] = set()
    matched_g: set[int] = set()

    for di, gi in pairs:
        if cost[di][gi] <= gate_m:
            matched_d.add(di)
            matched_g.add(gi)
            d, g = det_world[di], gt_visible[gi]
            match_lines.append([[d["x"], d["y"], 0.45], [float(g["x"]), float(g["y"]), 0.35]])
            if d["color"] == str(g.get("color", "")):
                tp_pts.append([d["x"], d["y"], 0.45])
            else:
                fp_pts.append([d["x"], d["y"], 0.45])
                fn_pts.append([float(g["x"]), float(g["y"]), 0.42])

    for di, d in enumerate(det_world):
        if di not in matched_d:
            fp_pts.append([d["x"], d["y"], 0.45])
    for gi, g in enumerate(gt_visible):
        if gi not in matched_g:
            fn_pts.append([float(g["x"]), float(g["y"]), 0.42])

    return tp_pts, fp_pts, fn_pts, match_lines


class RerunRunLogger:
    """Shared Rerun logger supporting both offline `.rrd` export and live gRPC streaming."""

    def __init__(
        self,
        run_id: str,
        *,
        rrd_path: Path | None = None,
        grpc_url: str | None = None,
        track_raw: dict[str, Any] | None = None,
        camera_names: list[str] | None = None,
    ) -> None:
        import rerun as rr

        self._rr = rr
        self.run_id = run_id
        self._traj_pts: list[list[float]] = []
        self._gt_cones: list[dict[str, Any]] = []
        self._cur_sim_time: float = 0.0
        self._last_wheel_t: float | None = None
        self._wheel_steer_rad: float = 0.0
        self._wheel_spin_rad: dict[str, float] = {"fl": 0.0, "fr": 0.0, "rl": 0.0, "rr": 0.0}
        self._wheel_hubs: dict[str, list[float]] = {
            "fl": [1.55, 0.61, 0.203],
            "fr": [1.55, -0.61, 0.203],
            "rl": [0.0, 0.61, 0.203],
            "rr": [0.0, -0.61, 0.203],
        }

        self._rec = rr.RecordingStream(application_id="fs_workbench", recording_id=run_id)
        blueprint = default_fsdw_blueprint(camera_names=camera_names)
        if rrd_path is not None:
            self._rec.save(str(rrd_path), default_blueprint=blueprint)
        elif grpc_url is not None:
            self._rec.connect_grpc(grpc_url, default_blueprint=blueprint)
        else:
            raise ValueError("Provide either rrd_path or grpc_url")
        self._rec.send_blueprint(blueprint)

        # REP-103 Right-Handed Z-up on both world and vehicle origins
        self._rec.log("world", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        self._rec.log("world/vehicle", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)

        if track_raw:
            self.log_static_track(track_raw)

        # Formula Student open-wheel chassis geometry in base_link (rear axle at origin, z=0 ground)
        self._rec.log(
            "world/vehicle/chassis",
            rr.Boxes3D(
                centers=[
                    [0.48, 0.0, 0.30],    # monocoque tub
                    [1.72, 0.0, 0.22],    # tapered nosecone
                    [0.54, 0.42, 0.25],   # left sidepod
                    [0.54, -0.42, 0.25],  # right sidepod
                    [2.18, 0.0, 0.11],    # front wing
                    [-0.36, 0.0, 0.92],   # rear wing
                    [0.35, 0.0, 0.82],    # main roll hoop
                    [1.65, 0.0, 0.36],    # nose LiDAR puck
                ],
                half_sizes=[
                    [0.74, 0.28, 0.21],
                    [0.52, 0.16, 0.11],
                    [0.48, 0.14, 0.15],
                    [0.48, 0.14, 0.15],
                    [0.16, 0.68, 0.05],
                    [0.20, 0.60, 0.12],
                    [0.04, 0.24, 0.28],
                    [0.065, 0.065, 0.05],
                ],
                colors=[
                    [109, 40, 217],   # royal purple monocoque
                    [249, 115, 22],   # racing orange nosecone stripe
                    [91, 33, 182],    # purple left sidepod
                    [91, 33, 182],    # purple right sidepod
                    [249, 115, 22],   # orange front wing
                    [249, 115, 22],   # orange rear wing
                    [30, 32, 38],     # carbon roll hoop
                    [250, 204, 21],   # nose LiDAR
                ],
                fill_mode="solid",
                labels=[run_id, "", "", "", "", "", "", "lidar"],
            ),
            static=True,
        )
        # 4 articulated wheels (dark slick tire + alloy spoke stripe + orange centerlock hub)
        for wname, hub in self._wheel_hubs.items():
            side = 1.0 if hub[1] > 0.0 else -1.0
            self._rec.log(
                f"world/vehicle/wheels/{wname}",
                rr.Boxes3D(
                    centers=[
                        [0.0, 0.0, 0.0],               # slick tire
                        [0.0, side * 0.106, 0.0],      # orange centerlock nut
                        [0.0, side * 0.102, 0.115],    # white sidewall rotation marker (top)
                        [0.0, side * 0.102, -0.115],   # white sidewall rotation marker (bottom)
                    ],
                    half_sizes=[
                        [0.203, 0.102, 0.203],
                        [0.045, 0.012, 0.045],
                        [0.025, 0.008, 0.065],
                        [0.025, 0.008, 0.065],
                    ],
                    colors=[
                        [24, 24, 28],
                        [249, 115, 22],
                        [236, 240, 246],
                        [236, 240, 246],
                    ],
                    fill_mode="solid",
                ),
                static=True,
            )
            self._rec.log(
                f"world/vehicle/wheels/{wname}",
                rr.Transform3D(translation=hub),
                static=True,
            )

    def log_static_track(self, track_raw: dict[str, Any]) -> None:
        rr = self._rr
        by_color: dict[str, list[tuple[float, float]]] = {
            "blue": [],
            "yellow": [],
            "orange_small": [],
            "orange_large": [],
        }
        self._gt_cones = []
        for c in track_raw.get("cones", []):
            col = str(c.get("color", "blue"))
            x, y = float(c["x"]), float(c["y"])
            by_color.setdefault(col, []).append((x, y))
            self._gt_cones.append({"x": x, "y": y, "color": col})

        for col, pts in by_color.items():
            if not pts:
                continue
            rgb, half = _CONE_COLORS_RGB.get(col, ([180, 180, 180], [0.114, 0.114, 0.1625]))
            centers = [[x, y, half[2]] for x, y in pts]
            half_sizes = [half for _ in pts]
            self._rec.log(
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
            self._rec.log(
                "world/track/centerline",
                rr.LineStrips3D([strip], colors=[[100, 116, 139]], radii=[0.04]),
                static=True,
            )

        obstacles = track_raw.get("obstacles", [])
        if obstacles:
            _obs_palette: dict[str, list[int]] = {
                "wall": [148, 163, 184],
                "barrier": [220, 64, 56],
                "fence": [176, 184, 196],
                "tent": [241, 245, 249],
                "grandstand": [100, 116, 139],
                "container": [37, 99, 235],
                "vehicle": [226, 232, 240],
                "spectator": [217, 179, 130],
                "tree": [34, 120, 56],
                "bush": [52, 140, 68],
                "mast": [160, 168, 180],
                "tripod": [36, 40, 46],
                "cone_stack": [249, 115, 22],
                "cone_spare": [234, 179, 8],
            }
            obs_centers: list[list[float]] = []
            obs_halves: list[list[float]] = []
            obs_quats: list[Any] = []
            obs_colors: list[list[int]] = []
            obs_labels: list[str] = []
            for idx, o in enumerate(obstacles):
                hx = 0.5 * float(o["length_x"])
                hy = 0.5 * float(o["width_y"])
                hz = 0.5 * float(o["height_z"])
                oz = float(o.get("z", 0.0))
                yaw = float(o.get("yaw", 0.0))
                obs_centers.append([float(o["x"]), float(o["y"]), oz + hz])
                obs_halves.append([hx, hy, hz])
                obs_quats.append(rr.Quaternion(xyzw=_euler_to_quat_xyzw(0.0, 0.0, yaw)))
                kind = str(o.get("kind", "wall"))
                obs_colors.append(_obs_palette.get(kind, [203, 213, 225]))
                obs_labels.append(str(o.get("name", f"{kind}_{idx}")))
            self._rec.log(
                "world/track/obstacles",
                rr.Boxes3D(
                    centers=obs_centers,
                    half_sizes=obs_halves,
                    quaternions=obs_quats,
                    colors=obs_colors,
                    labels=obs_labels,
                    fill_mode="solid",
                ),
                static=True,
            )

        ground_marks = track_raw.get("ground_marks", [])
        if ground_marks:
            _mark_colors: dict[str, list[int]] = {
                "chalk_limit": [196, 224, 58],
                "chalk_timing": [238, 64, 134],
                "chalk_keepout": [238, 64, 134],
                "legacy_chalk": [140, 150, 90],
                "legacy_line": [164, 166, 158],
                "skid_mark": [34, 36, 40],
                "tar_seam": [22, 23, 26],
                "asphalt_patch": [48, 50, 55],
                "drain_grate": [90, 96, 104],
            }
            m_centers: list[list[float]] = []
            m_halves: list[list[float]] = []
            m_quats: list[Any] = []
            m_cols: list[list[int]] = []
            for m in ground_marks:
                kind = str(m.get("kind", "chalk_limit"))
                m_centers.append([float(m["x"]), float(m["y"]), 0.006])
                m_halves.append([0.5 * float(m["length_x"]), 0.5 * float(m["width_y"]), 0.005])
                m_quats.append(rr.Quaternion(xyzw=_euler_to_quat_xyzw(0.0, 0.0, float(m.get("yaw", 0.0)))))
                m_cols.append(_mark_colors.get(kind, [160, 160, 160]))
            self._rec.log(
                "world/track/ground_marks",
                rr.Boxes3D(
                    centers=m_centers,
                    half_sizes=m_halves,
                    quaternions=m_quats,
                    colors=m_cols,
                    fill_mode="solid",
                ),
                static=True,
            )

    def set_time(self, sim_time_s: float) -> None:
        self._cur_sim_time = float(sim_time_s)
        self._rec.set_time("sim_time", duration=self._cur_sim_time)

    def _log_wheel_transforms(self) -> None:
        rr = self._rr
        delta = self._wheel_steer_rad
        if abs(delta) < 1e-6:
            d_fl, d_fr = 0.0, 0.0
        else:
            wb, tw = 1.55, 1.22
            turn_r = wb / math.tan(min(abs(delta), math.radians(40.0)))
            inner = math.atan2(wb, max(0.25, turn_r - 0.5 * tw))
            outer = math.atan2(wb, turn_r + 0.5 * tw)
            d_fl, d_fr = (inner, outer) if delta > 0.0 else (-outer, -inner)
        steers = {"fl": d_fl, "fr": d_fr, "rl": 0.0, "rr": 0.0}
        for wname, hub in self._wheel_hubs.items():
            # Intrinsic ZYX: spin around local wheel axle (+Y) first, then steer around vertical kingpin (+Z)
            q = _euler_to_quat_xyzw(0.0, self._wheel_spin_rad[wname], steers[wname])
            self._rec.log(
                f"world/vehicle/wheels/{wname}",
                rr.Transform3D(translation=hub, quaternion=rr.Quaternion(xyzw=q)),
            )

    def log_odometry(self, p: dict[str, Any]) -> None:
        rr = self._rr
        x, y, z = float(p["x"]), float(p["y"]), float(p.get("z", 0.0))
        roll = float(p.get("roll", 0.0))
        pitch = float(p.get("pitch", 0.0))
        yaw = float(p.get("yaw", 0.0))

        self._rec.log(
            "world/vehicle",
            rr.Transform3D(
                translation=[x, y, z],
                quaternion=rr.Quaternion(xyzw=_euler_to_quat_xyzw(roll, pitch, yaw)),
            ),
        )
        self._traj_pts.append([x, y, z + 0.08])
        if len(self._traj_pts) >= 2:
            self._rec.log(
                "world/trajectory",
                rr.LineStrips3D([self._traj_pts], colors=[[56, 189, 248]], radii=[0.08]),
            )

        self._rec.log("telemetry/motion/speed_mps", rr.Scalars(float(p.get("vx", 0.0))))
        self._rec.log("telemetry/lateral/yaw_rate_rads", rr.Scalars(float(p.get("yaw_rate", 0.0))))

    def log_control(self, p: dict[str, Any]) -> None:
        rr = self._rr
        self._wheel_steer_rad = float(p.get("steering_angle", 0.0))
        self._rec.log("telemetry/lateral/steering_rad", rr.Scalars(self._wheel_steer_rad))
        self._rec.log("telemetry/motion/accel_cmd_mps2", rr.Scalars(float(p.get("acceleration", 0.0))))
        self._log_wheel_transforms()

    def log_wheels(self, p: dict[str, Any]) -> None:
        rr = self._rr
        dt = 0.0 if self._last_wheel_t is None else max(0.0, min(0.5, self._cur_sim_time - self._last_wheel_t))
        self._last_wheel_t = self._cur_sim_time
        for k in ("fl", "fr", "rl", "rr"):
            if k in p:
                w = float(p[k])
                self._wheel_spin_rad[k] = (self._wheel_spin_rad[k] + w * dt) % (2.0 * math.pi)
                self._rec.log(f"telemetry/wheels/{k}", rr.Scalars(w))
        self._log_wheel_transforms()

    def log_imu(self, p: dict[str, Any]) -> None:
        rr = self._rr
        self._rec.log("telemetry/imu/ax", rr.Scalars(float(p.get("ax", 0.0))))
        self._rec.log("telemetry/imu/ay", rr.Scalars(float(p.get("ay", 0.0))))

    def log_camera_jpeg(self, camera_name: str, jpeg_bytes: bytes) -> None:
        """Log a synchronized compressed JPEG camera frame under ``sensors/<camera_name>``."""
        if not jpeg_bytes:
            return
        rr = self._rr
        self._rec.log(
            f"sensors/{camera_name}",
            rr.EncodedImage(contents=jpeg_bytes, media_type="image/jpeg"),
        )

    def log_lidar_points(
        self,
        pts: list[list[float]],
        *,
        frame: str = "base_link",
        extrinsics_xyz: tuple[float, float, float] = (1.65, 0.0, 0.35),
    ) -> None:
        """Log 3D LiDAR points under ``world/vehicle/lidar`` (base_link frame).

        Legacy MCAPs that stored raw sensor-frame points without ``frame: "base_link"``
        are automatically shifted by ``extrinsics_xyz`` so ground sits at z=0 and cones align.
        """
        if not pts:
            return
        rr = self._rr
        ox, oy, oz = (0.0, 0.0, 0.0) if frame == "base_link" else extrinsics_xyz
        positions: list[list[float]] = []
        colors: list[list[int]] = []
        for pt in pts:
            x, y, z = float(pt[0]) + ox, float(pt[1]) + oy, float(pt[2]) + oz
            intensity = float(pt[3]) if len(pt) > 3 else 50.0
            cone_id = int(pt[4]) if len(pt) > 4 else -1
            positions.append([x, y, z])
            if cone_id >= 0:
                # Retro-reflective / cone surface points highlighted bright magenta/cyan
                if intensity >= 150.0:
                    colors.append([250, 204, 21])  # retro-reflective stripe
                else:
                    colors.append([34, 211, 238])  # cone body
            elif cone_id == -2:
                # Static map obstacle / wall return
                colors.append([251, 146, 60])
            else:
                # Ground return colored subtly by intensity
                g = int(max(55, min(140, 60 + intensity * 0.4)))
                colors.append([g, g + 10, min(255, g + 25)])
        self._rec.log(
            "world/vehicle/lidar",
            rr.Points3D(positions=positions, colors=colors, radii=[0.04]),
        )

    def log_perception_cones(
        self,
        det_cones: list[dict[str, Any]],
        pose_x: float,
        pose_y: float,
        pose_yaw: float,
        gt_cones: list[dict[str, Any]] | None = None,
    ) -> None:
        """Log detected cones vs ground truth as color-coded TP / FP / FN + Hungarian match lines."""
        rr = self._rr
        gt_list = gt_cones if gt_cones is not None else self._gt_cones
        tp_pts, fp_pts, fn_pts, match_lines = _match_detections_world(
            det_cones, gt_list, pose_x, pose_y, pose_yaw
        )
        self._rec.log(
            "world/perception/tp",
            rr.Points3D(positions=tp_pts, colors=[[34, 197, 94]] * len(tp_pts), radii=[0.18]),
        )
        self._rec.log(
            "world/perception/fp",
            rr.Points3D(positions=fp_pts, colors=[[239, 68, 68]] * len(fp_pts), radii=[0.20]),
        )
        self._rec.log(
            "world/perception/fn",
            rr.Points3D(positions=fn_pts, colors=[[249, 115, 22]] * len(fn_pts), radii=[0.18]),
        )
        if match_lines:
            self._rec.log(
                "world/perception/matches",
                rr.LineStrips3D(match_lines, colors=[[134, 239, 172]] * len(match_lines), radii=[0.025]),
            )
        else:
            self._rec.log("world/perception/matches", rr.LineStrips3D([]))

    def log_planned_path(self, pts: list[list[float]]) -> None:
        if len(pts) < 2:
            return
        rr = self._rr
        strip = [[float(p[0]), float(p[1]), 0.12] for p in pts]
        self._rec.log(
            "world/planning/path",
            rr.LineStrips3D([strip], colors=[[16, 185, 129]], radii=[0.09]),
        )

    def log_race_state(self, p: dict[str, Any]) -> None:
        rr = self._rr
        self._rec.log("race/progress", rr.Scalars(float(p.get("progress", 0.0))))
        self._rec.log("race/cones_hit", rr.Scalars(float(p.get("cones_hit", 0))))

    def log_event(self, ev: dict[str, Any]) -> None:
        rr = self._rr
        ev_type = str(ev.get("type", "EVENT"))
        details = str(ev.get("details", ""))
        pen = float(ev.get("penalty_seconds", 0.0))
        level = (
            rr.TextLogLevel.WARN
            if ev_type in ("CONE_HIT", "OFF_COURSE", "DNF", "EMERGENCY")
            else rr.TextLogLevel.INFO
        )
        msg = f"{ev_type}: {details}" + (f" (+{pen:.2f}s)" if pen > 0 else "")
        self._rec.log("race/events", rr.TextLog(msg, level=level))

    def flush(self) -> None:
        self._rec.flush()


def export_run_to_rrd(run_dir: Path, out_rrd: Path | None = None) -> Path:
    """Convert a recorded FSD Workbench run directory into a rich 3D Rerun `.rrd` file."""
    run_dir = Path(run_dir).resolve()
    mcap_path = run_dir / "run.mcap"
    meta_path = run_dir / "metadata.json"
    if not meta_path.exists():
        meta_path = run_dir / "run_metadata.json"
    if not mcap_path.exists():
        raise FileNotFoundError(f"Missing MCAP file: {mcap_path}")

    meta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.exists() else {}
    run_id = str(meta.get("run_id", run_dir.name))
    track_name = str(meta.get("scenario", {}).get("track", ""))
    rrd_path = Path(out_rrd) if out_rrd is not None else (run_dir / "run.rrd")

    reader = McapReader(mcap_path)
    by_topic = reader.read_by_topic(log_time_order=True)
    track_raw = _find_track_yaml(track_name, run_dir=run_dir)

    cam_topics = sorted(
        t for t in by_topic if t.startswith("/fsdw/sensors/camera_") and t.endswith("/image_compressed")
    )
    cam_names = [t.split("/")[3] for t in cam_topics]

    logger = RerunRunLogger(
        run_id=run_id,
        rrd_path=rrd_path,
        track_raw=track_raw,
        camera_names=cam_names or None,
    )

    # Primary odometry: ground truth for sim runs, estimation odometry for real/vehicle runs
    gt_odom = by_topic.get("/fsdw/ground_truth/odometry", [])
    est_odom = by_topic.get("/fsdw/estimation/odometry", [])
    primary_odom = gt_odom if gt_odom else est_odom

    # Index pose by timestamp (ns) so perception cones can be transformed & matched against GT
    pose_by_ns: dict[int, tuple[float, float, float]] = {}
    for t_ns, p in primary_odom:
        t_s = float(p.get("time", t_ns * 1e-9))
        logger.set_time(t_s)
        logger.log_odometry(p)
        pose_by_ns[t_ns] = (float(p["x"]), float(p["y"]), float(p.get("yaw", 0.0)))

    # If both GT and estimation odometry exist, also draw estimation trajectory for visual drift check
    if gt_odom and est_odom:
        est_pts: list[list[float]] = []
        for t_ns, p in est_odom:
            est_pts.append([float(p["x"]), float(p["y"]), float(p.get("z", 0.0)) + 0.12])
            if len(est_pts) >= 2:
                logger.set_time(float(p.get("time", t_ns * 1e-9)))
                logger._rec.log(
                    "world/estimation/trajectory",
                    logger._rr.LineStrips3D([est_pts], colors=[[249, 115, 22]], radii=[0.06]),
                )

    for t_ns, p in by_topic.get("/fsdw/control/command", []):
        logger.set_time(t_ns * 1e-9)
        logger.log_control(p)

    for t_ns, p in by_topic.get("/fsdw/vehicle/wheel_speeds", []):
        logger.set_time(t_ns * 1e-9)
        logger.log_wheels(p)

    for t_ns, p in by_topic.get("/fsdw/sensors/imu_main/data", []):
        logger.set_time(t_ns * 1e-9)
        logger.log_imu(p)

    for t_ns, p in by_topic.get("/fsdw/sensors/lidar_main/points", []):
        logger.set_time(t_ns * 1e-9)
        pts = p.get("pts") or []
        if pts:
            frame = str(p.get("frame", "lidar_link"))
            logger.log_lidar_points(pts, frame=frame)

    if cam_topics:
        import base64

        for cam_topic, cname in zip(cam_topics, cam_names):
            for t_ns, p in by_topic.get(cam_topic, []):
                b64 = p.get("data_b64")
                if not b64:
                    continue
                logger.set_time(t_ns * 1e-9)
                logger.log_camera_jpeg(cname, base64.b64decode(b64))

    gt_snapshots = by_topic.get("/fsdw/ground_truth/cones", [])
    gt_idx = 0
    active_gt: list[dict[str, Any]] | None = None
    for t_ns, p in by_topic.get("/fsdw/perception/cones", []):
        while gt_idx < len(gt_snapshots) and gt_snapshots[gt_idx][0] <= t_ns:
            active_gt = gt_snapshots[gt_idx][1].get("cones", [])
            gt_idx += 1
        pose = pose_by_ns.get(t_ns)
        if pose is not None:
            logger.set_time(t_ns * 1e-9)
            logger.log_perception_cones(p.get("cones", []), pose[0], pose[1], pose[2], gt_cones=active_gt)

    for t_ns, p in by_topic.get("/fsdw/planning/path", []):
        logger.set_time(t_ns * 1e-9)
        logger.log_planned_path(p.get("points", []))

    for t_ns, p in by_topic.get("/fsdw/race/state", []):
        logger.set_time(t_ns * 1e-9)
        logger.log_race_state(p)

    for t_ns, ev in by_topic.get("/fsdw/race/events", []):
        logger.set_time(float(ev.get("time", t_ns * 1e-9)))
        logger.log_event(ev)

    logger.flush()
    return rrd_path


def start_rerun_web_viewer(
    bind: str = "0.0.0.0",
    port: int = 9090,
    grpc_port: int = 9876,
) -> subprocess.Popen[bytes] | None:
    """Start Rerun's self-hosted Rust/WASM web viewer + live gRPC proxy server."""
    rerun_bin = shutil.which("rerun")
    if not rerun_bin:
        return None
    env = os.environ.copy()
    env["RERUN_ANALYTICS"] = "0"
    return subprocess.Popen(
        [
            rerun_bin,
            "--serve-web",
            "--bind",
            bind,
            "--web-viewer-port",
            str(port),
            "--port",
            str(grpc_port),
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        env=env,
    )
