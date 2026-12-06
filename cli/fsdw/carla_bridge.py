"""Phase 2 CARLA 1.0 (UE 5.8) lockstep sensor renderer bridge (`fsdw carla`).

Architecture (ADR-0002 & ADR-0008):
  - ``_fsdw_core`` owns ALL vehicle dynamics (1 kHz OCD RWD+LSD), race control,
    timing, and canonical MCAP recording.
  - CARLA 1.0 runs with **physics disabled** on the ego actor and spawned FS cones,
    strictly as a synchronous, lockstep 3D sensor renderer (dual stereo RGB cameras,
    configurable resolution/FOV/weather/quality).
  - Coordinate convention: FSDW uses ROS right-handed ENU (+X fwd, +Y left, +Z up,
    CCW +yaw rad). CARLA/Unreal uses left-handed (+X fwd, +Y right, +Z up, CW +yaw deg).
"""

from __future__ import annotations

import argparse
import io
import json
import math
import queue
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from fsdw.envgen import build_race_environment
from fsdw.runner import (
    REPO_ROOT,
    _color_to_str,
    _extract_lidar_compact,
    _extract_local_plan,
    _git_sha,
    _import_core,
    load_rules,
    load_track,
    load_vehicle_profile,
    track_from_dict,
)

# Prefer MIT-licensed FSG-2026 Formula Student vehicle & props from FsdwAssets when installed.
PREFERRED_FS_VEHICLE_BLUEPRINT = "static.prop.fsg_formula_car"
PREFERRED_FS_CHASSIS_BLUEPRINT = "static.prop.fsg_formula_chassis"
PREFERRED_FS_WHEEL_L_BLUEPRINT = "static.prop.fsg_formula_wheel_l"
PREFERRED_FS_WHEEL_R_BLUEPRINT = "static.prop.fsg_formula_wheel_r"
FALLBACK_VEHICLE_BLUEPRINT = "vehicle.mini.cooper"

# Exact Formula Student wheel hub coordinates in FSDW right-handed body frame (+X fwd, +Y left, +Z up).
# Note: UE5's OBJ importer flips Y (y_ue = -y_obj), so wheel_r (+Y outer face in OBJ) faces -Y (LEFT) in UE5,
# and wheel_l (-Y outer face in OBJ) faces +Y (RIGHT) in UE5.
FS_WHEEL_HUBS_BODY: tuple[tuple[str, tuple[float, float, float], str], ...] = (
    ("fl", (1.55, 0.61, 0.203), PREFERRED_FS_WHEEL_R_BLUEPRINT),
    ("fr", (1.55, -0.61, 0.203), PREFERRED_FS_WHEEL_L_BLUEPRINT),
    ("rl", (0.0, 0.61, 0.203), PREFERRED_FS_WHEEL_R_BLUEPRINT),
    ("rr", (0.0, -0.61, 0.203), PREFERRED_FS_WHEEL_L_BLUEPRINT),
)

PREFERRED_FSG_CONE_BLUEPRINTS: dict[str, str] = {
    "blue": "static.prop.fsg_cone_blue",
    "yellow": "static.prop.fsg_cone_yellow",
    "orange_small": "static.prop.fsg_cone_orange_small",
    "orange_large": "static.prop.fsg_cone_orange_large",
    "unknown": "static.prop.fsg_cone_orange_small",
}

FSG_CLUTTER_BLUEPRINTS: dict[str, str | tuple[str, ...]] = {
    "barrier": "static.prop.fsg_tire_barrier",
    "tire_barrier": "static.prop.fsg_tire_barrier",
    "tent": "static.prop.fsg_pit_tent",
    "timing_gate": "static.prop.fsg_timing_gantry",
    "timing_tripod": "static.prop.fsg_timing_tripod",
    "pit_wall": "static.prop.fsg_pit_wall",
    "led_board": "static.prop.fsg_led_board",
    "tecpro_barrier": "static.prop.fsg_tecpro_barrier",
    "heras_fence": "static.prop.fsg_heras_fence",
    "hay_bale": "static.prop.fsg_hay_bale",
    "grandstand": "static.prop.fsg_grandstand",
    "shipping_container_blue": "static.prop.fsg_container_blue",
    "shipping_container_orange": "static.prop.fsg_container_orange",
    "floodlight_mast": "static.prop.fsg_floodlight_mast",
    "cone_stack_blue": "static.prop.fsg_cone_stack_blue",
    "cone_stack_yellow": "static.prop.fsg_cone_stack_yellow",
    "cone_stack_orange": "static.prop.fsg_cone_stack_orange",
    "tree_pine": ("static.prop.fsg_tree_pine_a", "static.prop.fsg_tree_pine_b"),
    "tree_maple": ("static.prop.fsg_tree_maple_a", "static.prop.fsg_tree_maple_b"),
    "tree_cypress": "static.prop.fsg_tree_cypress",
    "bush": ("static.prop.fsg_bush_a", "static.prop.fsg_bush_b"),
    "paddock_van": "vehicle.mercedes.sprinter",
    "paddock_ambulance": "vehicle.ford.ambulance",
}

FSG_GROUND_MARK_BLUEPRINTS: dict[str, str] = {
    "chalk_limit": "static.prop.fsg_chalk_line_2m",
    "legacy_chalk": "static.prop.fsg_chalk_line_2m",
    "chalk_timing": "static.prop.fsg_chalk_timing_4m",
    "chalk_keepout": "static.prop.fsg_chalk_keepout_box",
    "skid_mark": "static.prop.fsg_mark_skid",
    "tar_seam": "static.prop.fsg_mark_tar_seam",
    "asphalt_patch": "static.prop.fsg_mark_asphalt_patch",
    "legacy_line": "static.prop.fsg_mark_legacy_line",
    "drain_grate": "static.prop.fsg_mark_drain_grate",
}

CUSTOM_WEATHER_PRESETS: dict[str, dict[str, float]] = {
    "LowSunGlare": {
        "cloudiness": 15.0,
        "precipitation": 0.0,
        "precipitation_deposits": 10.0,
        "wind_intensity": 10.0,
        "sun_azimuth_angle": 180.0,
        "sun_altitude_angle": 7.0,
        "fog_density": 3.0,
        "fog_distance": 20.0,
        "wetness": 20.0,
        "scattering_intensity": 2.4,
        "mie_scattering_scale": 0.08,
        "rayleigh_scattering_scale": 0.04,
    },
    "OvercastFSG": {
        "cloudiness": 85.0,
        "precipitation": 0.0,
        "precipitation_deposits": 5.0,
        "wind_intensity": 20.0,
        "sun_azimuth_angle": 45.0,
        "sun_altitude_angle": 45.0,
        "fog_density": 8.0,
        "wetness": 15.0,
    },
    "EveningCloudy": {
        "cloudiness": 62.0,
        "precipitation": 0.0,
        "precipitation_deposits": 0.0,
        "wind_intensity": 15.0,
        "sun_azimuth_angle": 185.0,
        "sun_altitude_angle": 6.5,
        "fog_density": 6.0,
        "fog_distance": 55.0,
        "wetness": 0.0,
        "scattering_intensity": 2.2,
        "mie_scattering_scale": 0.06,
        "rayleigh_scattering_scale": 0.045,
    },
    "LightRainCloudy": {
        "cloudiness": 82.0,
        "precipitation": 30.0,
        "precipitation_deposits": 35.0,
        "wind_intensity": 25.0,
        "sun_azimuth_angle": 135.0,
        "sun_altitude_angle": 26.0,
        "fog_density": 8.0,
        "fog_distance": 45.0,
        "wetness": 70.0,
        "scattering_intensity": 1.2,
    },
    "WetFSG": {
        "cloudiness": 55.0,
        "precipitation": 15.0,
        "precipitation_deposits": 25.0,
        "wind_intensity": 25.0,
        "sun_azimuth_angle": 155.0,
        "sun_altitude_angle": 22.0,
        "fog_density": 5.0,
        "wetness": 65.0,
        "scattering_intensity": 1.3,
    },
    "RainFSG": {
        "cloudiness": 95.0,
        "precipitation": 100.0,
        "precipitation_deposits": 40.0,
        "wind_intensity": 55.0,
        "sun_azimuth_angle": 160.0,
        "sun_altitude_angle": 18.0,
        "fog_density": 10.0,
        "fog_distance": 15.0,
        "wetness": 85.0,
        "scattering_intensity": 1.4,
    },
}

# Physically motivated road-surface tire grip & rolling resistance modifiers per weather condition.
# Applied onto _fsdw_core VehicleParams (pacejka_d, pacejka_b, rolling_resistance) so wet/rainy runs
# authentically reduce peak grip, soften cornering stiffness, and increase standing-water rolling drag.
WEATHER_ROAD_CONDITIONS: dict[str, dict[str, Any]] = {
    "ClearNoon": {
        "surface_condition": "dry_warm",
        "grip_scale": 1.00,
        "stiffness_scale": 1.00,
        "rolling_resistance_scale": 1.00,
        "default_lidar_dropout": 0.0,
        "default_lidar_rain": 0.0,
    },
    "LowSunGlare": {
        "surface_condition": "dry_cooling",
        "grip_scale": 0.96,
        "stiffness_scale": 0.98,
        "rolling_resistance_scale": 1.02,
        "default_lidar_dropout": 0.0,
        "default_lidar_rain": 0.0,
    },
    "OvercastFSG": {
        "surface_condition": "dry_cool",
        "grip_scale": 0.93,
        "stiffness_scale": 0.96,
        "rolling_resistance_scale": 1.02,
        "default_lidar_dropout": 0.0,
        "default_lidar_rain": 0.0,
    },
    "EveningCloudy": {
        "surface_condition": "dry_twilight",
        "grip_scale": 0.92,
        "stiffness_scale": 0.95,
        "rolling_resistance_scale": 1.02,
        "default_lidar_dropout": 0.0,
        "default_lidar_rain": 0.0,
    },
    "WetFSG": {
        "surface_condition": "damp_puddles",
        "grip_scale": 0.72,
        "stiffness_scale": 0.86,
        "rolling_resistance_scale": 1.22,
        "default_lidar_dropout": 0.015,
        "default_lidar_rain": 0.005,
    },
    "LightRainCloudy": {
        "surface_condition": "wet_puddles",
        "grip_scale": 0.68,
        "stiffness_scale": 0.84,
        "rolling_resistance_scale": 1.28,
        "default_lidar_dropout": 0.02,
        "default_lidar_rain": 0.008,
    },
    "RainFSG": {
        "surface_condition": "standing_water",
        "grip_scale": 0.48,
        "stiffness_scale": 0.72,
        "rolling_resistance_scale": 1.55,
        "default_lidar_dropout": 0.06,
        "default_lidar_rain": 0.025,
    },
}


def resolve_weather_road_conditions(weather_name: str, *, grip_scale_override: float | None = None) -> dict[str, Any]:
    """Return road surface friction & drag modifiers for a weather preset name."""
    if weather_name in WEATHER_ROAD_CONDITIONS:
        cond = dict(WEATHER_ROAD_CONDITIONS[weather_name])
    else:
        wl = weather_name.lower()
        if "hardrain" in wl or "storm" in wl:
            cond = dict(WEATHER_ROAD_CONDITIONS["RainFSG"])
        elif "midrain" in wl or "rain" in wl:
            cond = dict(WEATHER_ROAD_CONDITIONS["LightRainCloudy"])
        elif "wet" in wl:
            cond = dict(WEATHER_ROAD_CONDITIONS["WetFSG"])
        elif "cloud" in wl or "sunset" in wl or "evening" in wl:
            cond = dict(WEATHER_ROAD_CONDITIONS["EveningCloudy"])
        else:
            cond = dict(WEATHER_ROAD_CONDITIONS["ClearNoon"])
    if grip_scale_override is not None:
        cond["grip_scale"] = max(0.2, min(1.5, float(grip_scale_override)))
    return cond


def ackermann_wheel_angles(
    steering_angle_rad: float,
    wheelbase_m: float = 1.55,
    track_width_m: float = 1.22,
) -> tuple[float, float]:
    """Compute exact Ackermann (front_left, front_right) wheel steer angles in radians (positive = left)."""
    delta = float(steering_angle_rad)
    if abs(delta) < 1e-6:
        return (0.0, 0.0)
    sign = 1.0 if delta > 0.0 else -1.0
    ad = min(abs(delta), math.radians(40.0))
    turn_r = wheelbase_m / math.tan(ad)
    half_t = 0.5 * track_width_m
    inner = math.atan2(wheelbase_m, max(0.25, turn_r - half_t))
    outer = math.atan2(wheelbase_m, turn_r + half_t)
    if sign > 0.0:  # left turn: FL is inner (tighter), FR is outer
        return (inner, outer)
    return (-outer, -inner)


def _rot_xyz_to_mat(roll: float, pitch: float, yaw: float) -> tuple[tuple[float, float, float], ...]:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def _mat_mul(
    a: tuple[tuple[float, float, float], ...],
    b: tuple[tuple[float, float, float], ...],
) -> tuple[tuple[float, float, float], ...]:
    return tuple(
        tuple(a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j] for j in range(3))
        for i in range(3)
    )


def _mat_to_euler_zyx(r: tuple[tuple[float, float, float], ...]) -> tuple[float, float, float]:
    """Extract singularity-safe intrinsic ZYX (roll, pitch, yaw) from a 3x3 rotation matrix."""
    sp = max(-1.0, min(1.0, -r[2][0]))
    pitch = math.asin(sp)
    if abs(sp) < 0.999999:
        roll = math.atan2(r[2][1], r[2][2])
        yaw = math.atan2(r[1][0], r[0][0])
    else:
        roll = 0.0
        yaw = math.atan2(-r[0][1], r[1][1])
    return (roll, pitch, yaw)


def compute_wheel_world_pose(
    ego_x: float,
    ego_y: float,
    ego_z: float,
    ego_roll: float,
    ego_pitch: float,
    ego_yaw: float,
    hub_local_xyz: tuple[float, float, float],
    steer_rad: float,
    spin_rad: float,
    *,
    origin_x: float = 0.0,
    origin_y: float = 0.0,
    origin_z: float = 0.0,
    origin_yaw_deg: float = 0.0,
) -> CarlaPose:
    """Compute exact 6-DOF CARLA world pose for an articulated spinning & steering wheel."""
    r_ego = _rot_xyz_to_mat(ego_roll, ego_pitch, ego_yaw)
    hx, hy, hz = hub_local_xyz
    wx = ego_x + r_ego[0][0] * hx + r_ego[0][1] * hy + r_ego[0][2] * hz
    wy = ego_y + r_ego[1][0] * hx + r_ego[1][1] * hy + r_ego[1][2] * hz
    wz = ego_z + r_ego[2][0] * hx + r_ego[2][1] * hy + r_ego[2][2] * hz

    # Spin around local wheel axle (+Y) first, then steer around vertical kingpin (+Z), then chassis pose
    r_local = _mat_mul(_rot_xyz_to_mat(0.0, 0.0, steer_rad), _rot_xyz_to_mat(0.0, spin_rad, 0.0))
    r_world = _mat_mul(r_ego, r_local)
    rw, pw, yw = _mat_to_euler_zyx(r_world)
    return fsdw_to_carla_pose(
        wx,
        wy,
        wz,
        roll_rad=rw,
        pitch_rad=pw,
        yaw_rad=yw,
        origin_x=origin_x,
        origin_y=origin_y,
        origin_z=origin_z,
        origin_yaw_deg=origin_yaw_deg,
    )


# CARLA 1.0 RGB camera optical & post-process presets (see assets/carla_postprocess/Fsdw*.json)
CAMERA_OPTICS_PRESETS: dict[str, dict[str, Any]] = {
    "clean": {
        "enable_postprocess_effects": True,
        "post_process_profile": "AutomotiveHDRClean",
        "lens_k": -1.0,
        "lens_kcube": 0.0,
        "lens_circle_falloff": 5.0,
        "lens_circle_multiplier": 0.0,
    },
    "realistic_fs": {
        "enable_postprocess_effects": True,
        "post_process_profile": "FsdwRealisticFS",
        "lens_k": -1.0,
        "lens_kcube": 0.0,
        "lens_circle_falloff": 5.0,
        "lens_circle_multiplier": 0.0,
    },
    "sun_glare": {
        "enable_postprocess_effects": True,
        "post_process_profile": "FsdwSunFlare",
        "lens_k": -1.0,
        "lens_kcube": 0.0,
        "lens_circle_falloff": 4.2,
        "lens_circle_multiplier": 0.12,
    },
    "rain_storm": {
        "enable_postprocess_effects": True,
        "post_process_profile": "FsdwRainStorm",
        "lens_k": -1.0,
        "lens_kcube": 0.0,
        "lens_circle_falloff": 4.0,
        "lens_circle_multiplier": 0.15,
    },
    "cinematic": {
        "enable_postprocess_effects": True,
        "post_process_profile": "Cinematic",
        "lens_k": -1.0,
        "lens_kcube": 0.0,
        "lens_circle_falloff": 5.0,
        "lens_circle_multiplier": 0.0,
    },
    "gopro": {
        "enable_postprocess_effects": True,
        "post_process_profile": "GoPro",
        "lens_k": -0.14,
        "lens_kcube": 0.02,
        "lens_circle_falloff": 3.8,
        "lens_circle_multiplier": 0.18,
    },
    "dashcam": {
        "enable_postprocess_effects": True,
        "post_process_profile": "Dashcam",
        "lens_k": -0.08,
        "lens_kcube": 0.0,
        "lens_circle_falloff": 4.5,
        "lens_circle_multiplier": 0.10,
    },
}

DEFAULT_CONE_BLUEPRINTS: dict[str, str] = {
    "blue": "static.prop.trafficcone01",
    "yellow": "static.prop.trafficcone02",
    "orange_small": "static.prop.constructioncone",
    "orange_large": "static.prop.constructioncone",
    "unknown": "static.prop.constructioncone",
}


@dataclass(frozen=True)
class CarlaPose:
    """Left-handed Unreal/CARLA pose (meters and degrees)."""

    x: float
    y: float
    z: float
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    yaw_deg: float = 0.0


@dataclass(frozen=True)
class CameraSpec:
    name: str
    width: int = 1280
    height: int = 720
    fov_deg: float = 90.0
    x: float = 0.90
    y: float = 0.0
    z: float = 1.05
    pitch_deg: float = -6.0
    yaw_deg: float = 0.0
    roll_deg: float = 0.0
    enable_postprocess_effects: bool = True
    post_process_profile: str = ""
    lens_k: float = -1.0
    lens_kcube: float = 0.0
    lens_circle_falloff: float = 5.0
    lens_circle_multiplier: float = 0.0


def default_stereo_rig(width: int = 1280, height: int = 720, baseline_m: float = 0.24, fov_deg: float = 90.0) -> list[CameraSpec]:
    """Return an unobstructed roof/roll-hoop mounted stereo RGB camera pair (spec/topics.md names)."""
    half_b = 0.5 * float(baseline_m)
    # In CARLA local vehicle coordinates, +Y is right and -Y is left; z=1.65 clears hatchback roof cleanly
    return [
        CameraSpec(name="camera_front_left", width=width, height=height, fov_deg=fov_deg, x=0.35, y=-half_b, z=1.65, pitch_deg=-8.0),
        CameraSpec(name="camera_front_right", width=width, height=height, fov_deg=fov_deg, x=0.35, y=half_b, z=1.65, pitch_deg=-8.0),
    ]


def fs_rollhoop_stereo_rig(
    width: int = 1280,
    height: int = 720,
    baseline_m: float = 0.24,
    fov_deg: float = 90.0,
    optics: str = "realistic_fs",
) -> list[CameraSpec]:
    """Return a true Formula Student main-roll-hoop stereo rig (z=1.22 m over nosecone & slicks)."""
    half_b = 0.5 * float(baseline_m)
    opt = CAMERA_OPTICS_PRESETS.get(optics, CAMERA_OPTICS_PRESETS["realistic_fs"])
    return [
        CameraSpec(name="camera_front_left", width=width, height=height, fov_deg=fov_deg, x=0.35, y=-half_b, z=1.22, pitch_deg=-8.0, **opt),
        CameraSpec(name="camera_front_right", width=width, height=height, fov_deg=fov_deg, x=0.35, y=half_b, z=1.22, pitch_deg=-8.0, **opt),
    ]


def resolve_carla_weather(carla_mod: Any, weather_name: str) -> Any:
    """Resolve either a built-in CARLA WeatherParameters preset or a custom FSG weather preset."""
    if weather_name in CUSTOM_WEATHER_PRESETS:
        return carla_mod.WeatherParameters(**CUSTOM_WEATHER_PRESETS[weather_name])
    return getattr(carla_mod.WeatherParameters, weather_name, None)


def pinhole_camera_info_dict(spec: CameraSpec, baseline_offset_m: float = 0.0) -> dict[str, Any]:
    """Compute standard ROS 2 CameraInfo matrices (K, D, R, P) for a pinhole CARLA RGB camera.

    For the right stereo camera, pass ``baseline_offset_m = +baseline_m`` so ``P[0,3] = -fx * B``.
    """
    w = int(spec.width)
    h = int(spec.height)
    fx = w / (2.0 * math.tan(math.radians(float(spec.fov_deg)) * 0.5))
    fy = fx
    cx = w * 0.5
    cy = h * 0.5
    tx = -fx * float(baseline_offset_m)
    return {
        "width": w,
        "height": h,
        "distortion_model": "plumb_bob",
        "d": [0.0, 0.0, 0.0, 0.0, 0.0],
        "k": [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
        "r": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        "p": [fx, 0.0, cx, tx, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
    }


def camera_spec_to_ros_extrinsics(spec: CameraSpec) -> dict[str, float]:
    """Convert a CARLA local-vehicle CameraSpec into ROS right-handed ``base_link`` ENU extrinsics.

    CARLA vehicle frame: +X forward, +Y right, +Z up, +pitch nose-up, +yaw CW.
    ROS ``base_link``:   +X forward, +Y left,  +Z up, +pitch nose-down, +yaw CCW.
    """
    return {
        "x": float(spec.x),
        "y": -float(spec.y),
        "z": float(spec.z),
        "roll": math.radians(float(spec.roll_deg)),
        "pitch": -math.radians(float(spec.pitch_deg)),
        "yaw": -math.radians(float(spec.yaw_deg)),
    }


def project_base_link_point_to_camera(
    x_b: float,
    y_b: float,
    z_b: float,
    spec: CameraSpec,
) -> tuple[float, float, float] | None:
    """Project a 3D point in ROS ``base_link`` ENU into pixel ``(u, v, depth_m)`` of ``spec``.

    Returns ``None`` if the point lies behind the camera (``depth_m <= 0.05``).
    Uses the exact inverse of ``camera_spec_to_ros_extrinsics`` + REP-103 optical axes
    (+Z forward, +X right, +Y down) and ``pinhole_camera_info_dict``.
    """
    ext = camera_spec_to_ros_extrinsics(spec)
    dx = float(x_b) - ext["x"]
    dy = float(y_b) - ext["y"]
    dz = float(z_b) - ext["z"]

    # R_base_cam = Rz(yaw) * Ry(pitch) * Rx(roll); transform base_link -> camera_link via R^T
    cr, sr = math.cos(ext["roll"]), math.sin(ext["roll"])
    cp, sp = math.cos(ext["pitch"]), math.sin(ext["pitch"])
    cy, sy = math.cos(ext["yaw"]), math.sin(ext["yaw"])

    r00 = cy * cp
    r01 = cy * sp * sr - sy * cr
    r02 = cy * sp * cr + sy * sr
    r10 = sy * cp
    r11 = sy * sp * sr + cy * cr
    r12 = sy * sp * cr - cy * sr
    r20 = -sp
    r21 = cp * sr
    r22 = cp * cr

    xc = r00 * dx + r10 * dy + r20 * dz
    yc = r01 * dx + r11 * dy + r21 * dz
    zc = r02 * dx + r12 * dy + r22 * dz

    # REP-103 camera_link (+X fwd, +Y left, +Z up) -> camera_optical (+Z fwd, +X right, +Y down)
    x_opt = -yc
    y_opt = -zc
    z_opt = xc
    if z_opt <= 0.05:
        return None

    info = pinhole_camera_info_dict(spec)
    fx = info["k"][0]
    fy = info["k"][4]
    cx = info["k"][2]
    cy_px = info["k"][5]
    u = fx * (x_opt / z_opt) + cx
    v = fy * (y_opt / z_opt) + cy_px
    return (u, v, z_opt)


def deskew_lidar_points_to_scan_end(
    lidar_points: list[tuple[float, float, float, float, int]],
    *,
    lidar_extrinsics_xyz: tuple[float, float, float],
    vx: float,
    vy: float,
    yaw_rate: float,
    scan_duration_s: float = 0.05,
) -> list[tuple[float, float, float, int]]:
    """Motion-compensate rolling-shutter LiDAR returns to end-of-scan ``base_link`` pose.

    ``_fsdw_core`` sweeps LiDAR azimuth slices across ``[t_start, t_end]`` while the car
    moves, stamping each point with ``t_offset = t_hit - t_start``. Because CARLA's
    global-shutter stereo cameras snap at ``t_end``, deskewing by ``dt_rem = scan_duration_s - t_offset``
    aligns rolling-shutter LiDAR returns to exact pixel lockstep with CARLA images.

    Input items: ``(x_lidar, y_lidar, z_lidar, t_offset_s, cone_id)``.
    Returns ``(x_base, y_base, z_base, cone_id)`` at ``t_end``.
    """
    lx, ly, lz = lidar_extrinsics_xyz
    out: list[tuple[float, float, float, int]] = []
    for px, py, pz, t_off, cid in lidar_points:
        dt_rem = max(0.0, float(scan_duration_s) - float(t_off))
        xb = float(px) + lx
        yb = float(py) + ly
        zb = float(pz) + lz
        if dt_rem > 1e-6:
            dx = xb - float(vx) * dt_rem
            dy = yb - float(vy) * dt_rem
            dyaw = -float(yaw_rate) * dt_rem
            c = math.cos(dyaw)
            s = math.sin(dyaw)
            xb = dx * c - dy * s
            yb = dx * s + dy * c
        out.append((xb, yb, zb, int(cid)))
    return out


def render_lidar_camera_overlay(
    image_bgra_or_path: bytes | memoryview | Path,
    width: int,
    height: int,
    lidar_points_base: list[tuple[float, float, float, int]],
    spec: CameraSpec,
    out_path: Path,
) -> dict[str, Any]:
    """Draw projected 3D LiDAR points (base_link) onto a CARLA RGB frame for sync verification.

    ``lidar_points_base`` items are ``(x, y, z, cone_id)`` where ``cone_id >= 0`` is a cone hit.
    """
    from PIL import Image, ImageDraw  # type: ignore[import-not-found]

    if isinstance(image_bgra_or_path, Path):
        im = Image.open(image_bgra_or_path).convert("RGB")
    else:
        im = Image.frombytes("RGBA", (int(width), int(height)), bytes(image_bgra_or_path), "raw", "BGRA").convert("RGB")
    draw = ImageDraw.Draw(im)

    cone_hits_in_fov = 0
    obstacle_hits_in_fov = 0
    ground_hits_in_fov = 0
    cone_pixel_centroids: dict[int, list[tuple[float, float, float]]] = {}

    for x, y, z, cid in lidar_points_base:
        proj = project_base_link_point_to_camera(x, y, z, spec)
        if proj is None:
            continue
        u, v, depth = proj
        if 0.0 <= u < spec.width and 0.0 <= v < spec.height:
            ui, vi = int(round(u)), int(round(v))
            if cid >= 0:
                cone_hits_in_fov += 1
                cone_pixel_centroids.setdefault(cid, []).append((u, v, depth))
                draw.ellipse((ui - 3, vi - 3, ui + 3, vi + 3), fill=(0, 255, 140), outline=(0, 40, 20))
            elif cid == -2:
                obstacle_hits_in_fov += 1
                draw.rectangle((ui - 2, vi - 2, ui + 2, vi + 2), fill=(255, 150, 30))
            else:
                ground_hits_in_fov += 1
                draw.point((ui, vi), fill=(255, 80, 200))

    # Draw bright yellow crosshair at each cone cluster's 2D LiDAR centroid
    for cid, pts in cone_pixel_centroids.items():
        mu = int(round(sum(p[0] for p in pts) / len(pts)))
        mv = int(round(sum(p[1] for p in pts) / len(pts)))
        draw.line((mu - 8, mv, mu + 8, mv), fill=(255, 255, 0), width=2)
        draw.line((mu, mv - 8, mu, mv + 8), fill=(255, 255, 0), width=2)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    im.save(out_path)
    return {
        "out_path": str(out_path),
        "cone_hits_in_fov": cone_hits_in_fov,
        "obstacle_hits_in_fov": obstacle_hits_in_fov,
        "ground_hits_in_fov": ground_hits_in_fov,
        "distinct_cones_in_fov": len(cone_pixel_centroids),
    }


def carla_bgra_to_rgb24(raw_data: bytes | memoryview, width: int, height: int) -> bytes:
    """Convert CARLA raw BGRA bytes (4 B/px) into tightly packed RGB24 bytes (3 B/px)."""
    from PIL import Image  # type: ignore[import-not-found]

    im = Image.frombytes("RGBA", (int(width), int(height)), bytes(raw_data), "raw", "BGRA").convert("RGB")
    return im.tobytes()


def carla_bgra_to_jpeg(raw_data: bytes | memoryview, width: int, height: int, quality: int = 85) -> bytes:
    """Encode CARLA raw BGRA bytes into JPEG bytes for low-bandwidth Gigabit LAN CIL streaming."""
    from PIL import Image  # type: ignore[import-not-found]

    im = Image.frombytes("RGBA", (int(width), int(height)), bytes(raw_data), "raw", "BGRA").convert("RGB")
    buf = io.BytesIO()
    im.save(buf, format="JPEG", quality=int(quality), subsampling=0)
    return buf.getvalue()


@dataclass
class CarlaBridgeConfig:
    host: str = "127.0.0.1"
    port: int = 2000
    timeout_s: float = 90.0
    map_name: str = "EmptyMap"
    weather: str = "ClearNoon"
    vehicle_blueprint: str = PREFERRED_FS_VEHICLE_BLUEPRINT
    fixed_delta_seconds: float = 0.05
    origin_x: float = 0.0
    origin_y: float = 0.0
    origin_z: float = 0.0
    origin_yaw_deg: float = 0.0
    spawn_cones: bool = True
    spawn_clutter: bool = True
    spawn_timing_gantry: bool = False
    spawn_asphalt_pad: bool = True
    articulated_wheels: bool = True
    reload_map: bool = False
    asphalt_pad_size_m: float = 400.0
    cameras: list[CameraSpec] = field(default_factory=lambda: default_stereo_rig(1280, 720))


def fsdw_to_carla_pose(
    x: float,
    y: float,
    z: float = 0.0,
    roll_rad: float = 0.0,
    pitch_rad: float = 0.0,
    yaw_rad: float = 0.0,
    *,
    origin_x: float = 0.0,
    origin_y: float = 0.0,
    origin_z: float = 0.0,
    origin_yaw_deg: float = 0.0,
) -> CarlaPose:
    """Convert right-handed ENU FSDW pose into left-handed Unreal/CARLA coordinates."""
    # Rotate (x, -y) by origin_yaw_deg in CARLA's left-handed frame
    rad = math.radians(origin_yaw_deg)
    ca = math.cos(rad)
    sa = math.sin(rad)
    lx = float(x)
    ly = -float(y)
    cx = origin_x + lx * ca - ly * sa
    cy = origin_y + lx * sa + ly * ca
    cz = origin_z + float(z)
    return CarlaPose(
        x=cx,
        y=cy,
        z=cz,
        roll_deg=math.degrees(float(roll_rad)),
        pitch_deg=-math.degrees(float(pitch_rad)),
        yaw_deg=origin_yaw_deg - math.degrees(float(yaw_rad)),
    )


def obstacle_box_mesh_carla(
    obs: dict[str, Any],
    *,
    origin_x: float = 0.0,
    origin_y: float = 0.0,
    origin_z: float = 0.0,
    origin_yaw_deg: float = 0.0,
) -> tuple[list[float], list[int]]:
    """Build a flat-shaded 24-vertex, 12-triangle CARLA mesh for a 3D FSDW StaticObstacle box.

    Matches C++20 ``intersect_obb`` geometry to millimeter precision: bottom-center ``(x, y, z)``,
    full extents ``(length_x, width_y, height_z)``, CCW ``yaw`` (rad) in FSDW right-handed ENU.
    Every face's triangle winding is enforced to face outward in UE 5.8 left-handed space.
    """
    ox = float(obs["x"])
    oy = float(obs["y"])
    oz = float(obs.get("z", 0.0))
    yaw = float(obs.get("yaw", 0.0))
    hx = 0.5 * float(obs["length_x"])
    hy = 0.5 * float(obs["width_y"])
    h = float(obs["height_z"])
    cy, sy = math.cos(yaw), math.sin(yaw)

    def _corner(lx: float, ly: float, lz: float) -> tuple[float, float, float]:
        wx = ox + lx * cy - ly * sy
        wy = oy + lx * sy + ly * cy
        wz = oz + lz
        cp = fsdw_to_carla_pose(
            wx,
            wy,
            wz,
            origin_x=origin_x,
            origin_y=origin_y,
            origin_z=origin_z,
            origin_yaw_deg=origin_yaw_deg,
        )
        return (cp.x, cp.y, cp.z)

    center_p = _corner(0.0, 0.0, 0.5 * h)
    # 8 corners: bottom (z=0) and top (z=h)
    c000 = _corner(-hx, -hy, 0.0)
    c100 = _corner(+hx, -hy, 0.0)
    c110 = _corner(+hx, +hy, 0.0)
    c010 = _corner(-hx, +hy, 0.0)
    c001 = _corner(-hx, -hy, h)
    c101 = _corner(+hx, -hy, h)
    c111 = _corner(+hx, +hy, h)
    c011 = _corner(-hx, +hy, h)

    quads = [
        (c001, c101, c111, c011),  # +Z top
        (c000, c010, c110, c100),  # -Z bottom
        (c000, c001, c011, c010),  # -X face
        (c100, c110, c111, c101),  # +X face
        (c000, c100, c101, c001),  # -Y face
        (c010, c011, c111, c110),  # +Y face
    ]

    verts: list[float] = []
    tris: list[int] = []
    for q0, q1, q2, q3 in quads:
        # In UE 5.8 left-handed ProceduralMeshComponent / spawn_custom_mesh, front-facing
        # triangles have outward normal along (q2 - q0) x (q1 - q0), i.e. (q1 - q0) x (q2 - q0)
        # pointing inward toward box_center.
        ux, uy, uz = q1[0] - q0[0], q1[1] - q0[1], q1[2] - q0[2]
        vx, vy, vz = q2[0] - q0[0], q2[1] - q0[1], q2[2] - q0[2]
        nx = uy * vz - uz * vy
        ny = uz * vx - ux * vz
        nz = ux * vy - uy * vx
        fx = 0.25 * (q0[0] + q1[0] + q2[0] + q3[0]) - center_p[0]
        fy = 0.25 * (q0[1] + q1[1] + q2[1] + q3[1]) - center_p[1]
        fz = 0.25 * (q0[2] + q1[2] + q2[2] + q3[2]) - center_p[2]
        if nx * fx + ny * fy + nz * fz > 0.0:
            q1, q3 = q3, q1
        base = len(verts) // 3
        for pt in (q0, q1, q2, q3):
            verts.extend(pt)
        tris.extend([base, base + 1, base + 2, base, base + 2, base + 3])

    return verts, tris


def _to_carla_transform(carla_mod: Any, p: CarlaPose) -> Any:
    return carla_mod.Transform(
        carla_mod.Location(x=p.x, y=p.y, z=p.z),
        carla_mod.Rotation(pitch=p.pitch_deg, yaw=p.yaw_deg, roll=p.roll_deg),
    )


def _select_cone_blueprint(bp_lib: Any, color: str) -> Any:
    for mapping in (PREFERRED_FSG_CONE_BLUEPRINTS, DEFAULT_CONE_BLUEPRINTS):
        pref = mapping.get(color, "static.prop.constructioncone")
        try:
            return bp_lib.find(pref)
        except Exception:
            continue
    matches = bp_lib.filter("*cone*")
    if not matches:
        raise RuntimeError("No cone blueprints found in CARLA blueprint library")
    return matches[0]


def _select_vehicle_blueprint(bp_lib: Any, preferred: str) -> Any:
    for cand in (preferred, PREFERRED_FS_VEHICLE_BLUEPRINT, FALLBACK_VEHICLE_BLUEPRINT):
        if not cand:
            continue
        try:
            return bp_lib.find(cand)
        except Exception:
            continue
    vehs = bp_lib.filter("vehicle.*")
    if not vehs:
        raise RuntimeError("No vehicle blueprints found in CARLA blueprint library")
    return vehs[0]


class CarlaLockstepBridge:
    """Synchronous, physics-off CARLA 1.0 renderer driven by ``_fsdw_core`` poses."""

    def __init__(self, cfg: CarlaBridgeConfig) -> None:
        import carla  # type: ignore[import-not-found]

        self._carla = carla
        self.cfg = cfg
        self.client = carla.Client(cfg.host, int(cfg.port))
        self.client.set_timeout(float(cfg.timeout_s))
        self.server_version = self.client.get_server_version()
        self.client_version = self.client.get_client_version()

        cur_world = self.client.get_world()
        cur_map = cur_world.get_map().name.split("/")[-1]
        if cfg.map_name and (cfg.reload_map or cfg.map_name != cur_map):
            self.world = self.client.load_world(cfg.map_name)
        else:
            self.world = cur_world

        self._orig_settings = self.world.get_settings()
        settings = self.world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = float(cfg.fixed_delta_seconds)
        self.world.apply_settings(settings)

        weather_preset = resolve_carla_weather(carla, cfg.weather)
        if weather_preset is not None:
            self.world.set_weather(weather_preset)

        self._bp_lib = self.world.get_blueprint_library()
        self._ego: Any = None
        self._wheel_actors: dict[str, tuple[Any, tuple[float, float, float]]] = {}
        self._cones: list[Any] = []
        self._clutter_actors: list[Any] = []
        self._cone_actors: dict[int, tuple[Any, CarlaPose]] = {}
        self._knocked_cone_ids: set[int] = set()
        self._cameras: list[tuple[CameraSpec, Any, queue.Queue[Any]]] = []

    def _spawn_runtime_asphalt_pad(self) -> bool:
        """Spawn seamless dark tarmac pad + grass apron at z=origin_z in EmptyMap.

        Prefers packaged textured ``static.prop.fsg_asphalt_pad`` & ``static.prop.fsg_grass_apron``
        from FsdwAssets (eliminating UE5's checkerboard WorldGridMaterial), falling back to
        ``world.spawn_custom_mesh`` when FsdwAssets 0.3.0+ is not installed.
        """
        cx, cy = float(self.cfg.origin_x), float(self.cfg.origin_y)
        z_road = float(self.cfg.origin_z)
        z_grass = z_road - 0.03
        try:
            road_bp = self._bp_lib.find("static.prop.fsg_asphalt_pad")
            road_actor = self.world.try_spawn_actor(
                road_bp, _to_carla_transform(self._carla, CarlaPose(x=cx, y=cy, z=z_road))
            )
            if road_actor is not None:
                try:
                    road_actor.set_simulate_physics(False)
                except Exception:
                    pass
                self._clutter_actors.append(road_actor)
                try:
                    grass_bp = self._bp_lib.find("static.prop.fsg_grass_apron")
                    grass_actor = self.world.try_spawn_actor(
                        grass_bp, _to_carla_transform(self._carla, CarlaPose(x=cx, y=cy, z=z_grass))
                    )
                    if grass_actor is not None:
                        try:
                            grass_actor.set_simulate_physics(False)
                        except Exception:
                            pass
                        self._clutter_actors.append(grass_actor)
                except Exception:
                    pass
                return True
        except Exception:
            pass

        spawn_fn = getattr(self.world, "spawn_custom_mesh", None)
        if spawn_fn is None:
            return False
        half_road = 0.5 * float(self.cfg.asphalt_pad_size_m)
        half_grass = half_road + 250.0

        # Flat asphalt quad at exact z = origin_z (matches _fsdw_core ground z=0.0)
        road_verts = [
            cx - half_road, cy - half_road, z_road,
            cx + half_road, cy - half_road, z_road,
            cx + half_road, cy + half_road, z_road,
            cx - half_road, cy + half_road, z_road,
        ]
        # Counter-clockwise / double-sided triangles so ground is visible from above regardless of winding
        quad_tris = [0, 1, 2, 0, 2, 3, 0, 2, 1, 0, 3, 2]
        spawn_fn(road_verts, quad_tris, "road")

        # Wide grass surround slightly below road level so horizon looks like a real FS airfield
        grass_verts = [
            cx - half_grass, cy - half_grass, z_grass,
            cx + half_grass, cy - half_grass, z_grass,
            cx + half_grass, cy + half_grass, z_grass,
            cx - half_grass, cy + half_grass, z_grass,
        ]
        spawn_fn(grass_verts, quad_tris, "grass")
        return True

    def _spawn_static_obstacles(self, track_raw: dict[str, Any]) -> int:
        """Spawn 3D static map obstacles via UE 5.8 custom mesh (skipping LiDAR-only mesh proxies)."""
        spawn_fn = getattr(self.world, "spawn_custom_mesh", None)
        obstacles = track_raw.get("obstacles", [])
        if spawn_fn is None or not obstacles:
            return 0
        count = 0
        for obs in obstacles:
            if not bool(obs.get("render_in_carla", True)):
                continue
            verts, tris = obstacle_box_mesh_carla(
                obs,
                origin_x=self.cfg.origin_x,
                origin_y=self.cfg.origin_y,
                origin_z=self.cfg.origin_z,
                origin_yaw_deg=self.cfg.origin_yaw_deg,
            )
            material = str(obs.get("material", "sidewalk"))
            spawn_fn(verts, tris, material)
            count += 1
        return count

    def _spawn_clutter_props(self, track_raw: dict[str, Any]) -> int:
        """Spawn MIT-licensed Hockenheimring trackside props, non-track cones, trees, vans & spectators."""
        count = 0
        items: list[dict[str, Any]] = list(track_raw.get("clutter", [])) if self.cfg.spawn_clutter else []
        if self.cfg.spawn_timing_gantry:
            for tl in track_raw.get("timing_lines", []):
                if tl.get("role") in ("start", "start_finish"):
                    p1, p2 = tl["p1"], tl["p2"]
                    mx = 0.5 * (float(p1["x"]) + float(p2["x"]))
                    my = 0.5 * (float(p1["y"]) + float(p2["y"]))
                    line_ang = math.atan2(float(p2["y"]) - float(p1["y"]), float(p2["x"]) - float(p1["x"]))
                    items.append({"kind": "timing_gate", "x": mx, "y": my, "yaw": line_ang - 0.5 * math.pi})
                    break

        walker_bps = list(self._bp_lib.filter("walker.pedestrian.*"))
        walker_idx = 0
        for idx, item in enumerate(items):
            kind = str(item.get("kind", ""))
            z_off = float(item.get("z", 0.0))
            bp = None
            if kind in ("cone_spare_upright", "cone_spare_knocked"):
                bp = _select_cone_blueprint(self._bp_lib, str(item.get("color", "orange_small")))
            elif kind == "spectator":
                if not walker_bps:
                    continue
                bp = walker_bps[walker_idx % len(walker_bps)]
                walker_idx += 1
                z_off += 0.95  # CARLA walker capsule origin sits at ~0.95 m above soles
            else:
                bp_spec = FSG_CLUTTER_BLUEPRINTS.get(kind)
                if not bp_spec:
                    continue
                candidates = bp_spec if isinstance(bp_spec, tuple) else (bp_spec,)
                chosen = candidates[idx % len(candidates)]
                for cand in (chosen, *candidates):
                    try:
                        bp = self._bp_lib.find(cand)
                        break
                    except Exception:
                        continue
            if bp is None:
                continue
            cp = fsdw_to_carla_pose(
                float(item["x"]),
                float(item["y"]),
                z_off,
                roll_rad=float(item.get("roll", 0.0)),
                pitch_rad=float(item.get("pitch", 0.0)),
                yaw_rad=float(item.get("yaw", 0.0)),
                origin_x=self.cfg.origin_x,
                origin_y=self.cfg.origin_y,
                origin_z=self.cfg.origin_z,
                origin_yaw_deg=self.cfg.origin_yaw_deg,
            )
            actor = self.world.try_spawn_actor(bp, _to_carla_transform(self._carla, cp))
            if actor is not None:
                try:
                    actor.set_simulate_physics(False)
                except Exception:
                    pass
                self._clutter_actors.append(actor)
                count += 1
        return count

    def _spawn_ground_marks(self, track_raw: dict[str, Any]) -> int:
        """Spawn textured FSG chalk lines, keep-out boxes, and unrelated tarmac marks."""
        marks = track_raw.get("ground_marks", [])
        if not marks:
            return 0
        count = 0
        for m in marks:
            kind = str(m.get("kind", ""))
            if kind in ("chalk_limit", "legacy_chalk"):
                mlen = float(m.get("length_x", 2.0))
                if mlen <= 1.0:
                    bp_name = "static.prop.fsg_chalk_line_05m"
                elif mlen >= 3.2:
                    bp_name = "static.prop.fsg_chalk_line_4m"
                else:
                    bp_name = "static.prop.fsg_chalk_line_2m"
            else:
                bp_name = FSG_GROUND_MARK_BLUEPRINTS.get(kind, "")
            if not bp_name:
                continue
            try:
                bp = self._bp_lib.find(bp_name)
            except Exception:
                continue
            cp = fsdw_to_carla_pose(
                float(m["x"]),
                float(m["y"]),
                float(m.get("z", 0.0)),
                yaw_rad=float(m.get("yaw", 0.0)),
                origin_x=self.cfg.origin_x,
                origin_y=self.cfg.origin_y,
                origin_z=self.cfg.origin_z,
                origin_yaw_deg=self.cfg.origin_yaw_deg,
            )
            actor = self.world.try_spawn_actor(bp, _to_carla_transform(self._carla, cp))
            if actor is not None:
                try:
                    actor.set_simulate_physics(False)
                except Exception:
                    pass
                self._clutter_actors.append(actor)
                count += 1
        return count

    def _spawn_painted_lines(self, track_raw: dict[str, Any]) -> int:
        """Paint crisp timing lines (and chalk limit lines if enabled) onto flat tarmac."""
        spawn_fn = getattr(self.world, "spawn_custom_mesh", None)
        if spawn_fn is None:
            return 0
        count = 0
        for tl in track_raw.get("timing_lines", []):
            p1, p2 = tl["p1"], tl["p2"]
            mx = 0.5 * (float(p1["x"]) + float(p2["x"]))
            my = 0.5 * (float(p1["y"]) + float(p2["y"]))
            dx = float(p2["x"]) - float(p1["x"])
            dy = float(p2["y"]) - float(p1["y"])
            width_y = max(0.5, math.hypot(dx, dy))
            yaw = math.atan2(dy, dx) - 0.5 * math.pi
            strip = {
                "x": mx,
                "y": my,
                "z": 0.002,
                "yaw": yaw,
                "length_x": 0.14,
                "width_y": width_y,
                "height_z": 0.006,
            }
            verts, tris = obstacle_box_mesh_carla(
                strip,
                origin_x=self.cfg.origin_x,
                origin_y=self.cfg.origin_y,
                origin_z=self.cfg.origin_z,
                origin_yaw_deg=self.cfg.origin_yaw_deg,
            )
            spawn_fn(verts, tris, "sidewalk")
            count += 1
        return count

    def setup_scene(self, track_raw: dict[str, Any]) -> dict[str, Any]:
        """Spawn flat tarmac (in EmptyMap), 3D walls/obstacles, props, physics-off ego, FS cones, and stereo rig."""
        asphalt_spawned = False
        if self.cfg.spawn_asphalt_pad and self.world.get_map().name.endswith("EmptyMap"):
            asphalt_spawned = self._spawn_runtime_asphalt_pad()
        obstacles_spawned = self._spawn_static_obstacles(track_raw)
        clutter_spawned = self._spawn_clutter_props(track_raw)
        marks_spawned = self._spawn_ground_marks(track_raw)
        lines_painted = (
            marks_spawned
            if marks_spawned > 0
            else (self._spawn_painted_lines(track_raw) if track_raw.get("surface", {}).get("painted_limit_lines") else 0)
        )

        sp = track_raw["start_pose"]
        ego_pose = fsdw_to_carla_pose(
            float(sp["x"]),
            float(sp["y"]),
            0.0,
            yaw_rad=float(sp["yaw"]),
            origin_x=self.cfg.origin_x,
            origin_y=self.cfg.origin_y,
            origin_z=self.cfg.origin_z,
            origin_yaw_deg=self.cfg.origin_yaw_deg,
        )
        veh_bp = _select_vehicle_blueprint(self._bp_lib, self.cfg.vehicle_blueprint)
        use_articulated = False
        if self.cfg.articulated_wheels and veh_bp.id in (PREFERRED_FS_VEHICLE_BLUEPRINT, PREFERRED_FS_CHASSIS_BLUEPRINT):
            try:
                chassis_bp = self._bp_lib.find(PREFERRED_FS_CHASSIS_BLUEPRINT)
                self._bp_lib.find(PREFERRED_FS_WHEEL_L_BLUEPRINT)
                self._bp_lib.find(PREFERRED_FS_WHEEL_R_BLUEPRINT)
                veh_bp = chassis_bp
                use_articulated = True
            except Exception:
                use_articulated = False

        self._ego = self.world.try_spawn_actor(veh_bp, _to_carla_transform(self._carla, ego_pose))
        if self._ego is None:
            raise RuntimeError(f"Failed to spawn ego vehicle {veh_bp.id} at {ego_pose}")
        self._ego.set_simulate_physics(False)

        self._wheel_actors.clear()
        if use_articulated:
            for wname, hub_xyz, wbp_id in FS_WHEEL_HUBS_BODY:
                wbp = self._bp_lib.find(wbp_id)
                wpose = compute_wheel_world_pose(
                    float(sp["x"]),
                    float(sp["y"]),
                    0.0,
                    0.0,
                    0.0,
                    float(sp["yaw"]),
                    hub_xyz,
                    0.0,
                    0.0,
                    origin_x=self.cfg.origin_x,
                    origin_y=self.cfg.origin_y,
                    origin_z=self.cfg.origin_z,
                    origin_yaw_deg=self.cfg.origin_yaw_deg,
                )
                wact = self.world.try_spawn_actor(wbp, _to_carla_transform(self._carla, wpose))
                if wact is not None:
                    try:
                        wact.set_simulate_physics(False)
                    except Exception:
                        pass
                    self._wheel_actors[wname] = (wact, hub_xyz)

        spawned_cones = 0
        self._cone_actors.clear()
        self._knocked_cone_ids.clear()
        if self.cfg.spawn_cones:
            for c in track_raw.get("cones", []):
                cp = fsdw_to_carla_pose(
                    float(c["x"]),
                    float(c["y"]),
                    float(c.get("z", 0.0)),
                    origin_x=self.cfg.origin_x,
                    origin_y=self.cfg.origin_y,
                    origin_z=self.cfg.origin_z,
                    origin_yaw_deg=self.cfg.origin_yaw_deg,
                )
                cbp = _select_cone_blueprint(self._bp_lib, str(c.get("color", "unknown")))
                actor = self.world.try_spawn_actor(cbp, _to_carla_transform(self._carla, cp))
                if actor is not None:
                    try:
                        actor.set_simulate_physics(False)
                    except Exception:
                        pass
                    self._cones.append(actor)
                    if "id" in c:
                        self._cone_actors[int(c["id"])] = (actor, cp)
                    spawned_cones += 1

        for cam_spec in self.cfg.cameras:
            cam_bp = self._bp_lib.find("sensor.camera.rgb")
            cam_bp.set_attribute("image_size_x", str(cam_spec.width))
            cam_bp.set_attribute("image_size_y", str(cam_spec.height))
            cam_bp.set_attribute("fov", str(cam_spec.fov_deg))
            for attr, val in (
                ("enable_postprocess_effects", "True" if cam_spec.enable_postprocess_effects else "False"),
                ("post_process_profile", cam_spec.post_process_profile),
                ("lens_k", str(cam_spec.lens_k)),
                ("lens_kcube", str(cam_spec.lens_kcube)),
                ("lens_circle_falloff", str(cam_spec.lens_circle_falloff)),
                ("lens_circle_multiplier", str(cam_spec.lens_circle_multiplier)),
            ):
                if val and cam_bp.has_attribute(attr):
                    cam_bp.set_attribute(attr, val)
            tf = self._carla.Transform(
                self._carla.Location(x=cam_spec.x, y=cam_spec.y, z=cam_spec.z),
                self._carla.Rotation(pitch=cam_spec.pitch_deg, yaw=cam_spec.yaw_deg, roll=cam_spec.roll_deg),
            )
            cam_actor = self.world.spawn_actor(cam_bp, tf, attach_to=self._ego)
            q: queue.Queue[Any] = queue.Queue()
            cam_actor.listen(q.put)
            self._cameras.append((cam_spec, cam_actor, q))

        return {
            "map": self.world.get_map().name,
            "asphalt_pad_spawned": asphalt_spawned,
            "obstacles_spawned": obstacles_spawned,
            "clutter_spawned": clutter_spawned,
            "lines_painted": lines_painted,
            "vehicle": self._ego.type_id,
            "articulated_wheels": len(self._wheel_actors) == 4,
            "cones_spawned": spawned_cones,
            "cameras": [c.name for c, _, _ in self._cameras],
        }

    def sync_knocked_cones(self, live_cones: Any) -> int:
        """Sync live 6-DOF poses of knocked, sliding, and nose-dragged cones from ``_fsdw_core``.

        Updates every disturbed cone every tick so sliding cones and cones wedged/dragged
        on the front nosecone stay in exact 6-DOF lockstep between LiDAR and CARLA cameras.
        """
        updated = 0
        for c in live_cones:
            cid = int(c.id)
            if not bool(c.knocked_over):
                continue
            entry = self._cone_actors.get(cid)
            if entry is None:
                continue
            actor, last_pose = entry
            roll = float(getattr(c, "roll", 0.0))
            pitch = float(getattr(c, "pitch", 1.48))
            yaw = float(getattr(c, "yaw", 0.0))
            new_pose = fsdw_to_carla_pose(
                float(c.x),
                float(c.y),
                float(c.z),
                roll_rad=roll,
                pitch_rad=pitch,
                yaw_rad=yaw,
                origin_x=self.cfg.origin_x,
                origin_y=self.cfg.origin_y,
                origin_z=self.cfg.origin_z,
                origin_yaw_deg=self.cfg.origin_yaw_deg,
            )
            moved = (
                cid not in self._knocked_cone_ids
                or abs(new_pose.x - last_pose.x) > 1e-3
                or abs(new_pose.y - last_pose.y) > 1e-3
                or abs(new_pose.z - last_pose.z) > 1e-3
                or abs(new_pose.yaw_deg - last_pose.yaw_deg) > 0.25
                or abs(new_pose.pitch_deg - last_pose.pitch_deg) > 0.25
            )
            if moved:
                self._knocked_cone_ids.add(cid)
                try:
                    actor.set_transform(_to_carla_transform(self._carla, new_pose))
                    self._cone_actors[cid] = (actor, new_pose)
                    updated += 1
                except Exception:
                    pass
        return updated

    def step_pose(
        self,
        x: float,
        y: float,
        z: float,
        roll_rad: float,
        pitch_rad: float,
        yaw_rad: float,
        *,
        steering_angle_rad: float = 0.0,
        wheel_spins_rad: tuple[float, float, float, float] | None = None,
        live_cones: Any = None,
        timeout_s: float = 30.0,
    ) -> dict[str, Any]:
        """Update ego, articulated wheels & knocked-cone transforms from ``_fsdw_core``, tick CARLA, and fetch frames."""
        pose = fsdw_to_carla_pose(
            x,
            y,
            z,
            roll_rad,
            pitch_rad,
            yaw_rad,
            origin_x=self.cfg.origin_x,
            origin_y=self.cfg.origin_y,
            origin_z=self.cfg.origin_z,
            origin_yaw_deg=self.cfg.origin_yaw_deg,
        )
        self._ego.set_transform(_to_carla_transform(self._carla, pose))
        if self._wheel_actors:
            d_fl, d_fr = ackermann_wheel_angles(steering_angle_rad)
            steers = {"fl": d_fl, "fr": d_fr, "rl": 0.0, "rr": 0.0}
            spins_t = wheel_spins_rad if wheel_spins_rad is not None else (0.0, 0.0, 0.0, 0.0)
            spins = {"fl": spins_t[0], "fr": spins_t[1], "rl": spins_t[2], "rr": spins_t[3]}
            for wname, (wact, hub_xyz) in self._wheel_actors.items():
                wpose = compute_wheel_world_pose(
                    x,
                    y,
                    z,
                    roll_rad,
                    pitch_rad,
                    yaw_rad,
                    hub_xyz,
                    steers[wname],
                    spins[wname],
                    origin_x=self.cfg.origin_x,
                    origin_y=self.cfg.origin_y,
                    origin_z=self.cfg.origin_z,
                    origin_yaw_deg=self.cfg.origin_yaw_deg,
                )
                wact.set_transform(_to_carla_transform(self._carla, wpose))
        if live_cones is not None:
            self.sync_knocked_cones(live_cones)
        frame_id = self.world.tick()
        frames: dict[str, Any] = {}
        for spec, _actor, q in self._cameras:
            while True:
                img = q.get(timeout=timeout_s)
                if img.frame >= frame_id:
                    frames[spec.name] = img
                    break
        return frames

    def close(self) -> None:
        for _spec, actor, _q in self._cameras:
            try:
                actor.stop()
            except Exception:
                pass
        to_destroy: list[Any] = [actor for _spec, actor, _q in self._cameras]
        to_destroy.extend(wact for wact, _hub in self._wheel_actors.values())
        to_destroy.extend(self._cones)
        to_destroy.extend(self._clutter_actors)
        if self._ego is not None:
            to_destroy.append(self._ego)
            self._ego = None
        self._cameras.clear()
        self._wheel_actors.clear()
        self._cones.clear()
        self._clutter_actors.clear()
        if to_destroy:
            try:
                cmds = [self._carla.command.DestroyActor(a) for a in to_destroy]
                self.client.apply_batch_sync(cmds, False)
            except Exception:
                for actor in to_destroy:
                    try:
                        actor.destroy()
                    except Exception:
                        pass
        try:
            self.world.apply_settings(self._orig_settings)
        except Exception:
            pass


def run_carla_lockstep_demo(
    *,
    track_path: Path,
    rules_path: Path,
    profile_path: Path,
    out_dir: Path,
    host: str = "127.0.0.1",
    port: int = 2000,
    map_name: str = "EmptyMap",
    weather: str = "ClearNoon",
    width: int = 640,
    height: int = 480,
    baseline_m: float = 0.24,
    warmup_ticks: int = 15,
    measured_ticks: int = 60,
    dynamics_backend: str = "open-car-dynamics",
    origin_x: float = 0.0,
    origin_y: float = 0.0,
    origin_z: float = 0.5,
    origin_yaw_deg: float = 0.0,
    seed: int = 7,
    record_mcap: bool = False,
    jpeg_quality: int = 80,
    lidar_dropout: float | None = None,
    lidar_rain: float | None = None,
    spawn_timing_gantry: bool = False,
    rollhoop_rig: bool = True,
    optics: str = "realistic_fs",
    target_speed: float = 11.0,
    max_lat_accel: float = 6.5,
    weather_affects_road: bool = True,
    grip_scale_override: float | None = None,
    venue: str = "hockenheim_fsg",
    difficulty: str = "easy",
    chalk_lines: bool = True,
    unrelated_ground_marks: bool = True,
    full_lap: bool = False,
) -> dict[str, Any]:
    """Run ``_fsdw_core`` in lockstep with CARLA 1.0 dual stereo cameras, optionally recording MCAP + JPEGs."""
    import base64
    import datetime as dt
    import hashlib
    import platform
    import yaml

    from fsdw.mcap_writer import McapWriter
    from fsdw.metrics import evaluate_mcap_run
    from fsdw.report import render_html_report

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
    rules, rules_raw = load_rules(core, rules_path, track_raw["discipline"])
    if full_lap:
        rules.laps = 1
        rules.separate_exploration_lap = False
        rules.dnf_timeout_s = max(float(rules.dnf_timeout_s), 120.0)
    vp, sensor_cfg, profile_raw = load_vehicle_profile(core, profile_path)

    road_cond = resolve_weather_road_conditions(weather, grip_scale_override=grip_scale_override)
    base_mu = float(vp.pacejka_d)
    base_b = float(vp.pacejka_b)
    base_rr = float(vp.rolling_resistance)
    if weather_affects_road:
        vp.pacejka_d = base_mu * float(road_cond["grip_scale"])
        vp.pacejka_b = base_b * float(road_cond["stiffness_scale"])
        vp.rolling_resistance = base_rr * float(road_cond["rolling_resistance_scale"])
    effective_lidar_dropout = float(
        road_cond["default_lidar_dropout"] if lidar_dropout is None else lidar_dropout
    )
    effective_lidar_rain = float(
        road_cond["default_lidar_rain"] if lidar_rain is None else lidar_rain
    )

    af = core.AutoFollowConfig()
    af.target_speed_m_s = float(target_speed)
    af.max_lateral_accel_m_s2 = float(max_lat_accel)
    af.max_accel_m_s2 = vp.max_accel_m_s2
    af.max_decel_m_s2 = vp.max_decel_m_s2
    af.max_steering_rad = vp.max_steering_angle_rad
    af.wheelbase_m = vp.wheelbase_m

    oc = core.OrchestratorConfig()
    oc.dynamics_backend = dynamics_backend
    oc.clock_mode = core.ClockMode.STEP_SYNCED
    oc.drive_mode = core.DriveMode.AUTO_FOLLOW
    oc.lidar.enabled = bool(record_mcap)
    oc.lidar.dropout_prob = effective_lidar_dropout
    oc.lidar.rain_clutter_prob = effective_lidar_rain
    oc.seed = int(seed)
    oc.start_immediately = True
    oc.steering_delay_ms = float(profile_raw["actuation"]["steering_delay_ms"])
    oc.brake_delay_ms = float(profile_raw["actuation"]["brake_delay_ms"])
    oc.drive_delay_ms = float(profile_raw["actuation"].get("drive_delay_ms", 15.0))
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
    lidar_ext = (
        float(oc.lidar.extrinsics.x),
        float(oc.lidar.extrinsics.y),
        float(oc.lidar.extrinsics.z),
        float(oc.lidar.extrinsics.roll),
        float(oc.lidar.extrinsics.pitch),
        float(oc.lidar.extrinsics.yaw),
    )

    orch = core.Orchestrator(track, rules, vp, sensor_cfg, af, oc)
    orch.reset(int(seed))

    out_dir.mkdir(parents=True, exist_ok=True)
    cams = (
        fs_rollhoop_stereo_rig(width=width, height=height, baseline_m=baseline_m, optics=optics)
        if rollhoop_rig
        else default_stereo_rig(width=width, height=height, baseline_m=baseline_m)
    )
    cfg = CarlaBridgeConfig(
        host=host,
        port=port,
        map_name=map_name,
        weather=weather,
        fixed_delta_seconds=float(oc.control_dt_s),
        origin_x=origin_x,
        origin_y=origin_y,
        origin_z=origin_z,
        origin_yaw_deg=origin_yaw_deg,
        spawn_timing_gantry=spawn_timing_gantry,
        cameras=cams,
    )

    cl_pts = [(float(p["x"]), float(p["y"])) for p in track_raw.get("centerline", [])]
    bridge = CarlaLockstepBridge(cfg)
    try:
        scene = bridge.setup_scene(track_raw)

        # Warm-up ticks (shader compilation & initial vehicle motion)
        last_frames: dict[str, Any] = {}
        st: Any = None
        wheel_spins = [0.0, 0.0, 0.0, 0.0]
        dt_ctrl = float(oc.control_dt_s)

        def _advance_wheels(gt_state: Any) -> tuple[float, tuple[float, float, float, float]]:
            wheel_spins[0] = (wheel_spins[0] + float(gt_state.wheels.fl_rad_s) * dt_ctrl) % (2.0 * math.pi)
            wheel_spins[1] = (wheel_spins[1] + float(gt_state.wheels.fr_rad_s) * dt_ctrl) % (2.0 * math.pi)
            wheel_spins[2] = (wheel_spins[2] + float(gt_state.wheels.rl_rad_s) * dt_ctrl) % (2.0 * math.pi)
            wheel_spins[3] = (wheel_spins[3] + float(gt_state.wheels.rr_rad_s) * dt_ctrl) % (2.0 * math.pi)
            return float(gt_state.wheels.steering_angle), (
                wheel_spins[0],
                wheel_spins[1],
                wheel_spins[2],
                wheel_spins[3],
            )

        if full_lap:
            # Warm up UE5/Vulkan shaders at the start pose without skipping the start line in the recording
            sp_init = track_raw["start_pose"]
            for _ in range(max(1, warmup_ticks)):
                last_frames = bridge.step_pose(
                    float(sp_init["x"]), float(sp_init["y"]), 0.0, 0.0, 0.0, float(sp_init["yaw"]),
                    steering_angle_rad=0.0,
                    wheel_spins_rad=(0.0, 0.0, 0.0, 0.0),
                    live_cones=orch.live_cones(),
                )
        else:
            for _ in range(max(1, warmup_ticks)):
                st = orch.step()
                gt = st.ground_truth
                steer_rad, spins_rad = _advance_wheels(gt)
                last_frames = bridge.step_pose(
                    gt.pose.x, gt.pose.y, gt.pose.z, gt.pose.roll, gt.pose.pitch, gt.pose.yaw,
                    steering_angle_rad=steer_rad,
                    wheel_spins_rad=spins_rad,
                    live_cones=orch.live_cones(),
                )

        max_run_ticks = max(int(measured_ticks), 1500) if full_lap else max(1, int(measured_ticks))
        executed_ticks = 0
        mcap_path = out_dir / "run.mcap"
        writer_ctx = McapWriter(mcap_path) if record_mcap else None
        all_events: list[dict[str, Any]] = []
        all_laps: list[dict[str, Any]] = []
        trajectory: list[tuple[float, float, float]] = []
        cam_frames_recorded = 0

        t0 = time.perf_counter()
        if writer_ctx is not None:
            (out_dir / "track.yaml").write_text(yaml.safe_dump(track_raw, sort_keys=False), encoding="utf-8")
            with writer_ctx as writer:
                ch_odom = writer.register_json_channel("/fsdw/ground_truth/odometry", "fsdw/GroundTruthOdometry")
                ch_cmd = writer.register_json_channel("/fsdw/control/command", "fsdw/ControlCommand")
                ch_wheels = writer.register_json_channel("/fsdw/vehicle/wheel_speeds", "fsdw/WheelSpeeds")
                ch_imu = writer.register_json_channel("/fsdw/sensors/imu_main/data", "fsdw/Imu")
                ch_race = writer.register_json_channel("/fsdw/race/state", "fsdw/RaceState")
                ch_events = writer.register_json_channel("/fsdw/race/events", "fsdw/RaceEvent")
                ch_laps = writer.register_json_channel("/fsdw/race/laps", "fsdw/LapResult")
                ch_lidar = writer.register_json_channel("/fsdw/sensors/lidar_main/points", "fsdw/LidarPointsCompact")
                ch_perc = writer.register_json_channel("/fsdw/perception/cones", "fsdw/ConeArray")
                ch_plan = writer.register_json_channel("/fsdw/planning/path", "fsdw/Path2D")
                ch_cams = {
                    c.name: writer.register_json_channel(
                        f"/fsdw/sensors/{c.name}/image_compressed", "fsdw/CompressedImage"
                    )
                    for c in cfg.cameras
                }

                for seq in range(max_run_ticks):
                    st = orch.step()
                    executed_ticks += 1
                    gt = st.ground_truth
                    steer_rad, spins_rad = _advance_wheels(gt)
                    last_frames = bridge.step_pose(
                        gt.pose.x, gt.pose.y, gt.pose.z, gt.pose.roll, gt.pose.pitch, gt.pose.yaw,
                        steering_angle_rad=steer_rad,
                        wheel_spins_rad=spins_rad,
                        live_cones=orch.live_cones(),
                    )
                    t_ns = int(round(st.sim_time * 1e9))
                    trajectory.append((gt.pose.x, gt.pose.y, gt.vx))
                    writer.write_json_message(
                        ch_odom, t_ns,
                        {
                            "time": st.sim_time,
                            "x": gt.pose.x, "y": gt.pose.y, "z": gt.pose.z,
                            "roll": gt.pose.roll, "pitch": gt.pose.pitch, "yaw": gt.pose.yaw,
                            "vx": gt.vx, "vy": gt.vy, "yaw_rate": gt.yaw_rate,
                        },
                        sequence=seq,
                    )
                    writer.write_json_message(
                        ch_cmd, t_ns,
                        {
                            "stamp": st.applied_command.stamp,
                            "steering_angle": st.applied_command.steering_angle,
                            "acceleration": st.applied_command.acceleration,
                        },
                        sequence=seq,
                    )
                    writer.write_json_message(
                        ch_wheels, t_ns,
                        {
                            "fl": gt.wheels.fl_rad_s, "fr": gt.wheels.fr_rad_s,
                            "rl": gt.wheels.rl_rad_s, "rr": gt.wheels.rr_rad_s,
                            "steering_angle": gt.wheels.steering_angle,
                        },
                        sequence=seq,
                    )
                    writer.write_json_message(
                        ch_imu, t_ns,
                        {
                            "ax": st.imu.linear_acceleration.x, "ay": st.imu.linear_acceleration.y,
                            "az": st.imu.linear_acceleration.z, "gx": st.imu.angular_velocity.x,
                            "gy": st.imu.angular_velocity.y, "gz": st.imu.angular_velocity.z,
                        },
                        sequence=seq,
                    )
                    writer.write_json_message(
                        ch_race, t_ns,
                        {
                            "status": st.race.status.name, "as_state": st.race.as_state.name,
                            "current_lap": st.race.current_lap, "elapsed_time": st.race.elapsed_time,
                            "cones_hit": st.race.cones_hit, "off_course_count": st.race.off_course_count,
                            "penalty_time": st.race.penalty_time, "progress": st.race.progress,
                        },
                        sequence=seq,
                    )
                    lidar_compact = _extract_lidar_compact(
                        orch.lidar_points(),
                        lidar_extrinsics=lidar_ext,
                        vx=float(gt.vx),
                        vy=float(gt.vy),
                        yaw_rate=float(gt.yaw_rate),
                        scan_duration_s=float(oc.control_dt_s),
                    )
                    writer.write_json_message(
                        ch_lidar, t_ns, {"frame": "base_link", "pts": lidar_compact}, sequence=seq
                    )
                    det_cones = [
                        {
                            "id": int(c.id), "x": round(float(c.x), 3), "y": round(float(c.y), 3),
                            "z": round(float(c.z), 3), "color": _color_to_str(core, c.color),
                            "confidence": round(float(c.confidence), 3),
                        }
                        for c in st.mock_cones
                    ]
                    writer.write_json_message(ch_perc, t_ns, {"cones": det_cones}, sequence=seq)
                    plan_pts = _extract_local_plan(cl_pts, bool(track.closed_loop), gt.pose.x, gt.pose.y)
                    writer.write_json_message(ch_plan, t_ns, {"points": plan_pts}, sequence=seq)

                    for cname, img in last_frames.items():
                        if cname in ch_cams:
                            jpg = carla_bgra_to_jpeg(img.raw_data, width, height, quality=jpeg_quality)
                            writer.write_json_message(
                                ch_cams[cname], t_ns,
                                {
                                    "format": "jpeg",
                                    "width": int(width),
                                    "height": int(height),
                                    "data_b64": base64.b64encode(jpg).decode("ascii"),
                                },
                                sequence=seq,
                            )
                            cam_frames_recorded += 1

                    for ev in st.new_events:
                        ev_d = {
                            "time": ev.time, "type": ev.type.name, "cone_id": ev.cone_id,
                            "penalty_seconds": ev.penalty_seconds, "x": ev.location.x,
                            "y": ev.location.y, "details": ev.details,
                        }
                        all_events.append(ev_d)
                        writer.write_json_message(ch_events, int(round(ev.time * 1e9)), ev_d)
                    for lap in st.new_laps:
                        lap_d = {
                            "lap_number": lap.lap_number, "is_exploration_lap": lap.is_exploration_lap,
                            "lap_time": lap.lap_time, "cones_hit": lap.cones_hit,
                            "off_course_count": lap.off_course_count,
                            "penalty_time": lap.penalty_time, "valid": lap.valid,
                        }
                        all_laps.append(lap_d)
                        writer.write_json_message(ch_laps, t_ns, lap_d)
                    if orch.is_done():
                        break
        else:
            for _ in range(max_run_ticks):
                st = orch.step()
                executed_ticks += 1
                gt = st.ground_truth
                steer_rad, spins_rad = _advance_wheels(gt)
                last_frames = bridge.step_pose(
                    gt.pose.x, gt.pose.y, gt.pose.z, gt.pose.roll, gt.pose.pitch, gt.pose.yaw,
                    steering_angle_rad=steer_rad,
                    wheel_spins_rad=spins_rad,
                    live_cones=orch.live_cones(),
                )
                if orch.is_done():
                    break
        dt_s = time.perf_counter() - t0
        fps = max(1, executed_ticks) / max(1e-6, dt_s)

        saved: dict[str, str] = {}
        for cam_name, img in last_frames.items():
            png_path = out_dir / f"{cam_name}_{width}x{height}.png"
            img.save_to_disk(str(png_path))
            saved[cam_name] = str(png_path)

        if record_mcap and mcap_path.exists():
            now_utc = dt.datetime.now(dt.timezone.utc)
            run_id = out_dir.name
            final_race = orch.race_summary()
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
                "run_id": run_id,
                "spec_version": "0.1.0",
                "created_at": now_utc.strftime("%Y-%m-%dT%H:%M:%SZ"),
                "source": "sim",
                "loop": "sil",
                "clock": "step_synced",
                "ros_distro": profile_raw["ros_distro"],
                "drive_mode": "auto_follow",
                "perception_mode": "raw",
                "ecu": profile_raw["ecu"]["mode"],
                "recording": "debug_compressed",
                "camera_transport": "jpeg_mcap",
                "stack": {"name": "fsdw-auto-follow", "git_sha": _git_sha()},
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
                    "carla": bridge.server_version,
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
                report_path, metadata, summary_dict, live_cones_meta, trajectory, all_laps, all_events, metrics=metrics
            )

        summary = {
            "client_version": bridge.client_version,
            "server_version": bridge.server_version,
            "scene": scene,
            "environment": track_raw.get("environment", {}),
            "track": track_raw["name"],
            "weather": weather,
            "road_conditions": {
                "weather_affects_road": bool(weather_affects_road),
                "surface_condition": road_cond["surface_condition"],
                "grip_scale": round(float(road_cond["grip_scale"] if weather_affects_road else 1.0), 3),
                "effective_pacejka_d": round(float(vp.pacejka_d), 3),
                "effective_pacejka_b": round(float(vp.pacejka_b), 3),
                "effective_rolling_resistance": round(float(vp.rolling_resistance), 4),
                "lidar_dropout": effective_lidar_dropout,
                "lidar_rain": effective_lidar_rain,
            },
            "dynamics": dynamics_backend,
            "resolution": f"{width}x{height}",
            "num_cameras": len(cfg.cameras),
            "measured_ticks": executed_ticks,
            "elapsed_s": round(dt_s, 3),
            "lockstep_fps": round(fps, 2),
            "ms_per_step": round(1000.0 / max(1e-6, fps), 2),
            "final_speed_m_s": round(float(st.ground_truth.vx), 2),
            "record_mcap": bool(record_mcap),
            "cam_frames_recorded": cam_frames_recorded,
            "saved_frames": saved,
        }
        (out_dir / "carla_bridge_summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        return summary
    finally:
        bridge.close()


def register_cli(sub: argparse._SubParsersAction) -> None:  # type: ignore[type-arg]
    p = sub.add_parser("carla", help="CARLA 1.0 (UE 5.8) lockstep FS camera renderer bridge")
    csub = p.add_subparsers(dest="carla_cmd", required=True)

    p_run = csub.add_parser("run", help="Step _fsdw_core in lockstep with CARLA 1.0 dual stereo cameras")
    p_run.add_argument("--track", type=Path, default=REPO_ROOT / "spec/examples/track_trackdrive.yaml")
    p_run.add_argument("--rules", type=Path, default=REPO_ROOT / "spec/examples/rules_fsg_2026.yaml")
    p_run.add_argument("--profile", type=Path, default=REPO_ROOT / "spec/examples/vehicle_profile.yaml")
    p_run.add_argument("--out", type=Path, default=REPO_ROOT / "runs/carla-demo")
    p_run.add_argument("--host", default="127.0.0.1")
    p_run.add_argument("--port", type=int, default=2000)
    p_run.add_argument("--map", dest="map_name", default="EmptyMap")
    p_run.add_argument("--weather", default="ClearNoon", help="CARLA preset or LowSunGlare/OvercastFSG/WetFSG/RainFSG")
    p_run.add_argument("--width", type=int, default=640)
    p_run.add_argument("--height", type=int, default=480)
    p_run.add_argument("--baseline", type=float, default=0.24)
    p_run.add_argument("--warmup", type=int, default=15)
    p_run.add_argument("--ticks", type=int, default=60)
    p_run.add_argument("--dynamics", default="open-car-dynamics")
    p_run.add_argument("--origin-x", type=float, default=0.0)
    p_run.add_argument("--origin-y", type=float, default=0.0)
    p_run.add_argument("--origin-z", type=float, default=0.5)
    p_run.add_argument("--origin-yaw", type=float, default=0.0)
    p_run.add_argument("--record-mcap", action="store_true", help="Record run.mcap with synced stereo JPEGs + LiDAR")
    p_run.add_argument("--jpeg-quality", type=int, default=80)
    p_run.add_argument("--lidar-dropout", type=float, default=None, help="Override LiDAR dropout prob (default: auto from weather)")
    p_run.add_argument("--lidar-rain", type=float, default=None, help="Override LiDAR rain clutter prob (default: auto from weather)")
    p_run.add_argument("--no-weather-physics", action="store_true", help="Disable weather-to-road friction & rolling-resistance scaling")
    p_run.add_argument("--grip-scale", type=float, default=None, help="Override tire grip multiplier (e.g. 0.55 for wet slicks)")
    p_run.add_argument("--spawn-gantry", action="store_true")
    p_run.add_argument("--venue", default="hockenheim_fsg", choices=["hockenheim_fsg", "clean"], help="Race venue backdrop (default: hockenheim_fsg)")
    p_run.add_argument("--difficulty", default="easy", choices=["easy", "hard"], help="Environment distractor level (default: easy)")
    p_run.add_argument("--no-chalk-lines", action="store_true", help="Disable FSG chalk ground markings")
    p_run.add_argument("--no-unrelated-marks", action="store_true", help="Disable unrelated tarmac marks (skids, tar seams, legacy paint)")
    p_run.add_argument("--full-lap", action="store_true", help="Record a complete 1/1 lap from standing start to clean stop")
    p_run.add_argument("--optics", default="realistic_fs", help="Camera optics preset: clean/realistic_fs/sun_glare/rain_storm/cinematic/gopro/dashcam")
    p_run.add_argument("--target-speed", type=float, default=11.0)
    p_run.set_defaults(func=_cmd_carla_run)


def _cmd_carla_run(args: argparse.Namespace) -> int:
    res = run_carla_lockstep_demo(
        track_path=args.track.resolve(),
        rules_path=args.rules.resolve(),
        profile_path=args.profile.resolve(),
        out_dir=args.out.resolve(),
        host=args.host,
        port=args.port,
        map_name=args.map_name,
        weather=args.weather,
        width=args.width,
        height=args.height,
        baseline_m=args.baseline,
        warmup_ticks=args.warmup,
        measured_ticks=args.ticks,
        dynamics_backend=args.dynamics,
        origin_x=args.origin_x,
        origin_y=args.origin_y,
        origin_z=args.origin_z,
        origin_yaw_deg=args.origin_yaw,
        record_mcap=args.record_mcap,
        jpeg_quality=args.jpeg_quality,
        lidar_dropout=args.lidar_dropout,
        lidar_rain=args.lidar_rain,
        spawn_timing_gantry=args.spawn_gantry,
        optics=args.optics,
        target_speed=args.target_speed,
        weather_affects_road=not bool(args.no_weather_physics),
        grip_scale_override=args.grip_scale,
        venue=args.venue,
        difficulty=args.difficulty,
        chalk_lines=not bool(args.no_chalk_lines),
        unrelated_ground_marks=not bool(args.no_unrelated_marks),
        full_lap=bool(args.full_lap),
    )
    print(json.dumps(res, indent=2))
    return 0
