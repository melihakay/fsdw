"""Pure-Python unit tests for CARLA 1.0 lockstep bridge transforms and stereo rig config."""

from __future__ import annotations

import math

from fsdw.carla_bridge import (
    CarlaBridgeConfig,
    default_stereo_rig,
    fsdw_to_carla_pose,
    pinhole_camera_info_dict,
)


def test_fsdw_to_carla_enu_to_left_handed_transform() -> None:
    # +Y left in FSDW ENU -> -Y in CARLA left-handed; +90 deg CCW yaw -> -90 deg CW yaw
    p = fsdw_to_carla_pose(x=10.0, y=2.5, z=0.4, roll_rad=0.1, pitch_rad=0.2, yaw_rad=math.pi / 2.0)
    assert abs(p.x - 10.0) < 1e-6
    assert abs(p.y - (-2.5)) < 1e-6
    assert abs(p.z - 0.4) < 1e-6
    assert abs(p.yaw_deg - (-90.0)) < 1e-6
    assert abs(p.pitch_deg - (-math.degrees(0.2))) < 1e-6
    assert abs(p.roll_deg - math.degrees(0.1)) < 1e-6


def test_fsdw_to_carla_with_origin_rotation() -> None:
    # 90 deg origin yaw maps local +X into CARLA +Y
    p = fsdw_to_carla_pose(x=5.0, y=0.0, origin_x=100.0, origin_y=200.0, origin_z=1.0, origin_yaw_deg=90.0)
    assert abs(p.x - 100.0) < 1e-6
    assert abs(p.y - 205.0) < 1e-6
    assert abs(p.z - 1.0) < 1e-6
    assert abs(p.yaw_deg - 90.0) < 1e-6


def test_default_stereo_rig_symmetry_and_camera_info() -> None:
    cams = default_stereo_rig(width=1280, height=720, baseline_m=0.24, fov_deg=90.0)
    assert len(cams) == 2
    left, right = cams
    assert left.name == "camera_front_left" and right.name == "camera_front_right"
    assert left.width == 1280 and left.height == 720
    assert right.y - left.y == 0.24
    assert left.z >= 1.5  # unobstructed above roof/hood
    cfg = CarlaBridgeConfig()
    assert len(cfg.cameras) == 2

    info_l = pinhole_camera_info_dict(left, baseline_offset_m=0.0)
    info_r = pinhole_camera_info_dict(right, baseline_offset_m=0.24)
    # At 90 deg horizontal FOV, fx == width / 2 == 640.0
    assert abs(info_l["k"][0] - 640.0) < 1e-5
    assert info_l["p"][3] == 0.0
    assert abs(info_r["p"][3] - (-640.0 * 0.24)) < 1e-4
