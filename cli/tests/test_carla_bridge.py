"""Pure-Python unit tests for CARLA 1.0 lockstep bridge transforms and stereo rig config."""

from __future__ import annotations

import math

from fsdw.carla_bridge import (
    CarlaBridgeConfig,
    camera_spec_to_ros_extrinsics,
    default_stereo_rig,
    deskew_lidar_points_to_scan_end,
    fsdw_to_carla_pose,
    pinhole_camera_info_dict,
    project_base_link_point_to_camera,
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


def test_lidar_to_stereo_camera_projection_and_disparity() -> None:
    cams = default_stereo_rig(width=1280, height=720, baseline_m=0.24, fov_deg=90.0)
    left, right = cams
    ext_l = camera_spec_to_ros_extrinsics(left)
    ext_r = camera_spec_to_ros_extrinsics(right)
    # Left camera has +Y in ROS base_link; right camera has -Y; pitch nose-down is +8 deg in ROS
    assert abs(ext_l["y"] - 0.12) < 1e-6
    assert abs(ext_r["y"] - (-0.12)) < 1e-6
    assert ext_l["pitch"] > 0.0

    # A cone 10 m ahead on centerline (x=10.35, y=0, z=0.25) projects identically in v,
    # with exact pinhole stereo disparity u_left - u_right = fx * B / depth
    pl = project_base_link_point_to_camera(10.35, 0.0, 0.25, left)
    pr = project_base_link_point_to_camera(10.35, 0.0, 0.25, right)
    assert pl is not None and pr is not None
    ul, vl, dl = pl
    ur, vr, dr = pr
    assert abs(vl - vr) < 1e-4
    assert abs(dl - dr) < 1e-4
    expected_disp = 640.0 * 0.24 / dl
    assert abs((ul - ur) - expected_disp) < 1e-3


def test_lidar_motion_deskew_compensates_rolling_shutter() -> None:
    # Driving straight at 10 m/s over a 50 ms scan: a beam hit at t_offset=0.01 s
    # (40 ms before scan end) must shift backward by 10.0 * 0.04 = 0.40 m in X
    pts = [(5.0, -2.0, 0.0, 0.01, 42)]
    deskewed = deskew_lidar_points_to_scan_end(
        pts,
        lidar_extrinsics_xyz=(1.65, 0.0, 0.35),
        vx=10.0,
        vy=0.0,
        yaw_rate=0.0,
        scan_duration_s=0.05,
    )
    xb, yb, zb, cid = deskewed[0]
    assert cid == 42
    assert abs(xb - (5.0 + 1.65 - 0.40)) < 1e-6
    assert abs(yb - (-2.0)) < 1e-6
    assert abs(zb - 0.35) < 1e-6


def test_cone_nose_drag_lidar_occlusion_and_side_slide() -> None:
    import pytest

    try:
        from fsdw.runner import REPO_ROOT, _import_core, load_rules, load_vehicle_profile

        core = _import_core()
    except Exception:
        pytest.skip("_fsdw_core not compiled in this environment")

    rules, _ = load_rules(core, REPO_ROOT / "spec/examples/rules_fsg_2026.yaml", "acceleration")
    vp, sc, _ = load_vehicle_profile(core, REPO_ROOT / "spec/examples/vehicle_profile.yaml")

    track = core.Track()
    track.name = "cone-interaction-test"
    track.discipline = "acceleration"
    track.closed_loop = False
    sp = core.Pose6Dof()
    track.start_pose = sp

    # Cone 1 directly on nose centerline -> dragged on nose; Cone 2 behind it -> occluded from LiDAR!
    # Cone 3 clipped by side bodywork -> knocked over and slides outward (not dragged).
    c1 = core.Cone()
    c1.id, c1.x, c1.y, c1.z, c1.color = 1, 6.0, 0.02, 0.0, core.ConeColor.BLUE
    c2 = core.Cone()
    c2.id, c2.x, c2.y, c2.z, c2.color = 2, 18.0, 0.02, 0.0, core.ConeColor.YELLOW
    c3 = core.Cone()
    c3.id, c3.x, c3.y, c3.z, c3.color = 3, 4.5, 0.72, 0.0, core.ConeColor.ORANGE_SMALL
    track.cones = [c1, c2, c3]
    track.centerline = [core.Vec2(0.0, 0.0), core.Vec2(40.0, 0.0)]

    af = core.AutoFollowConfig()
    oc = core.OrchestratorConfig()
    oc.dynamics_backend = "single-track-mf"
    oc.clock_mode = core.ClockMode.STEP_SYNCED
    oc.drive_mode = core.DriveMode.AUTONOMOUS
    oc.lidar.enabled = True
    lp = core.Pose6Dof()
    lp.x, lp.y, lp.z = 1.65, 0.0, 0.35
    oc.lidar.extrinsics = lp
    oc.start_immediately = True
    oc.seed = 7

    orch = core.Orchestrator(track, rules, vp, sc, af, oc)
    orch.reset(7)

    # First check: before hitting Cone 1, let's drive straight until x > 10 m
    cmd = core.ControlCommand()
    cmd.longitudinal_mode = core.LongitudinalMode.ACCELERATION
    cmd.steering_angle = 0.0
    cmd.acceleration = 6.0

    dragged_seen = False
    occluded_cone2 = False
    for _ in range(45):  # 2.25 s -> ~15 m travel
        cmd.stamp = orch.sim_time()
        st = orch.step(cmd)
        cones = {int(c.id): c for c in orch.live_cones()}
        if cones[1].dragged and st.ground_truth.pose.x > 8.0:
            dragged_seen = True
            # Cone 1 must ride ahead on the car's nosecone
            assert cones[1].x > st.ground_truth.pose.x + 1.5
            # Cone 2 directly ahead at 18 m must be occluded by Cone 1 wedged in front of LiDAR!
            hits_c2 = [p for p in orch.lidar_points() if int(p.cone_id) == 2]
            if len(hits_c2) == 0:
                occluded_cone2 = True
            break

    assert dragged_seen, "Front-center cone impact should wedge and drag cone on nose"
    assert occluded_cone2, "Nose-dragged cone must occlude forward LiDAR beams to cones behind it"

    cones_mid = {int(c.id): c for c in orch.live_cones()}
    assert cones_mid[3].knocked_over is True
    assert cones_mid[3].dragged is False
    assert cones_mid[3].y > 0.85, "Side-clipped cone should slide outward off bodywork"

    # Now steer hard to generate |ay| > 5.5 m/s^2 and shake Cone 1 off the nose
    cmd.steering_angle = 0.35
    cmd.acceleration = 1.0
    shed = False
    for _ in range(25):
        cmd.stamp = orch.sim_time()
        orch.step(cmd)
        cones = {int(c.id): c for c in orch.live_cones()}
        if not cones[1].dragged:
            shed = True
            break
    assert shed, "Hard cornering should shed the nose-dragged cone back onto the asphalt"
