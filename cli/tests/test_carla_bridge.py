"""Pure-Python unit tests for CARLA 1.0 lockstep bridge transforms and stereo rig config."""

from __future__ import annotations

import math

from fsdw.carla_bridge import (
    CAMERA_OPTICS_PRESETS,
    CUSTOM_WEATHER_PRESETS,
    FSG_CLUTTER_BLUEPRINTS,
    PREFERRED_FS_VEHICLE_BLUEPRINT,
    CarlaBridgeConfig,
    camera_spec_to_ros_extrinsics,
    default_stereo_rig,
    deskew_lidar_points_to_scan_end,
    fs_rollhoop_stereo_rig,
    fsdw_to_carla_pose,
    obstacle_box_mesh_carla,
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


def test_obstacle_box_mesh_carla_geometry() -> None:
    obs = {
        "kind": "wall",
        "x": 12.0,
        "y": 2.0,
        "z": 0.0,
        "yaw": 0.0,
        "length_x": 0.4,
        "width_y": 4.0,
        "height_z": 1.8,
    }
    verts, tris = obstacle_box_mesh_carla(obs, origin_z=0.5)
    assert len(verts) == 24 * 3
    assert len(tris) == 12 * 3
    pts = [(verts[i], verts[i + 1], verts[i + 2]) for i in range(0, len(verts), 3)]
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    zs = [p[2] for p in pts]
    assert abs(min(xs) - 11.8) < 1e-6 and abs(max(xs) - 12.2) < 1e-6
    # FSDW y=2.0 maps to CARLA y=-2.0, spanning [-4.0, 0.0]
    assert abs(min(ys) - (-4.0)) < 1e-6 and abs(max(ys) - 0.0) < 1e-6
    assert abs(min(zs) - 0.5) < 1e-6 and abs(max(zs) - 2.3) < 1e-6
    # Verify every triangle has UE 5.8 front-facing outward normal (p2 - p0) x (p1 - p0)
    cx, cy, cz = 12.0, -2.0, 1.4
    for i in range(0, len(tris), 3):
        p0, p1, p2 = pts[tris[i]], pts[tris[i + 1]], pts[tris[i + 2]]
        ux, uy, uz = p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]
        vx, vy, vz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
        nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
        mx = (p0[0] + p1[0] + p2[0]) / 3.0 - cx
        my = (p0[1] + p1[1] + p2[1]) / 3.0 - cy
        mz = (p0[2] + p1[2] + p2[2]) / 3.0 - cz
        assert nx * mx + ny * my + nz * mz > 0.0


def test_lidar_sees_wall_and_occludes_cone_behind_it(tmp_path) -> None:
    import json
    import pytest
    import yaml

    try:
        from fsdw.runner import REPO_ROOT, _import_core, load_rules, load_track, load_vehicle_profile

        core = _import_core()
    except Exception:
        pytest.skip("_fsdw_core not compiled in this environment")

    track_doc = {
        "spec_version": "0.1.0",
        "name": "wall-lidar-test",
        "discipline": "acceleration",
        "source": "designed",
        "closed_loop": False,
        "start_pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
        "timing_lines": [
            {"name": "start", "role": "start", "p1": {"x": 1.0, "y": -2.0}, "p2": {"x": 1.0, "y": 2.0}},
            {"name": "finish", "role": "finish", "p1": {"x": 30.0, "y": -2.0}, "p2": {"x": 30.0, "y": 2.0}},
        ],
        "cones": [
            {"id": 1, "x": 6.0, "y": 0.0, "color": "blue"},       # in front of wall -> visible
            {"id": 2, "x": 14.0, "y": 0.0, "color": "yellow"},    # behind wall -> occluded!
            {"id": 3, "x": 14.0, "y": 3.5, "color": "blue"},      # beside wall -> visible
        ],
        "obstacles": [
            {
                "id": 0,
                "name": "concrete_barrier",
                "kind": "wall",
                "x": 10.0,
                "y": 0.0,
                "z": 0.0,
                "yaw": 0.0,
                "length_x": 0.4,
                "width_y": 4.0,
                "height_z": 2.0,
                "reflectivity": 105.0,
                "material": "sidewalk",
            }
        ],
        "centerline": [{"x": 0.0, "y": 0.0}, {"x": 30.0, "y": 0.0}],
    }
    # Validate track YAML against canonical track.schema.json
    jsonschema = pytest.importorskip("jsonschema")
    schema = json.loads((REPO_ROOT / "spec/schemas/track.schema.json").read_text(encoding="utf-8"))
    jsonschema.validate(instance=track_doc, schema=schema)

    track_path = tmp_path / "wall_track.yaml"
    track_path.write_text(yaml.safe_dump(track_doc), encoding="utf-8")

    track, _ = load_track(core, track_path)
    assert len(track.obstacles) == 1
    rules, _ = load_rules(core, REPO_ROOT / "spec/examples/rules_fsg_2026.yaml", "acceleration")
    vp, sc, _ = load_vehicle_profile(core, REPO_ROOT / "spec/examples/vehicle_profile.yaml")

    af = core.AutoFollowConfig()
    oc = core.OrchestratorConfig()
    oc.dynamics_backend = "single-track-mf"
    oc.drive_mode = core.DriveMode.MANUAL
    oc.lidar.enabled = True
    oc.lidar.range_noise_std_m = 0.0
    oc.start_immediately = True
    oc.seed = 7

    orch = core.Orchestrator(track, rules, vp, sc, af, oc)
    orch.reset(7)
    orch.step(core.ControlCommand())

    pts = orch.lidar_points()
    wall_pts = [p for p in pts if int(p.cone_id) == -2]
    c1_pts = [p for p in pts if int(p.cone_id) == 1]
    c2_pts = [p for p in pts if int(p.cone_id) == 2]
    c3_pts = [p for p in pts if int(p.cone_id) == 3]

    assert len(wall_pts) >= 100
    # Wall front face is at world x = 9.8 m, LiDAR extrinsics x = 1.65 m -> local x = 8.15 m
    xs = [float(p.x) + float(oc.lidar.extrinsics.x) for p in wall_pts]
    assert abs(min(xs) - 9.8) < 0.05 and abs(max(xs) - 9.8) < 0.05
    assert len(c1_pts) >= 5
    assert len(c2_pts) == 0, "Wall must occlude cone directly behind it"
    assert len(c3_pts) >= 2, "Cone beside the wall must remain visible"


def test_extract_lidar_compact_aligns_ground_and_cones_in_world() -> None:
    import pytest

    try:
        from fsdw.runner import (
            REPO_ROOT,
            _extract_lidar_compact,
            _import_core,
            load_rules,
            load_track,
            load_vehicle_profile,
        )

        core = _import_core()
    except Exception:
        pytest.skip("_fsdw_core not compiled in this environment")

    track, raw = load_track(core, REPO_ROOT / "spec/examples/track_trackdrive.yaml")
    rules, _ = load_rules(core, REPO_ROOT / "spec/examples/rules_fsg_2026.yaml", raw["discipline"])
    vp, sc, _ = load_vehicle_profile(core, REPO_ROOT / "spec/examples/vehicle_profile.yaml")

    af = core.AutoFollowConfig()
    af.target_speed_m_s = 11.0
    af.max_lateral_accel_m_s2 = 6.5
    af.max_accel_m_s2 = vp.max_accel_m_s2
    af.max_decel_m_s2 = vp.max_decel_m_s2
    af.max_steering_rad = vp.max_steering_angle_rad
    af.wheelbase_m = vp.wheelbase_m

    oc = core.OrchestratorConfig()
    oc.dynamics_backend = "open-car-dynamics"
    oc.drive_mode = core.DriveMode.AUTO_FOLLOW
    oc.lidar.enabled = True
    oc.lidar.range_noise_std_m = 0.0
    oc.start_immediately = True
    oc.seed = 7

    orch = core.Orchestrator(track, rules, vp, sc, af, oc)
    orch.reset(7)

    # Drive 100 steps (5.0 s) into a fast turn (~11 m/s, nonzero yaw_rate)
    st = None
    for _ in range(100):
        st = orch.step()

    gt = st.ground_truth
    ext = (
        float(oc.lidar.extrinsics.x),
        float(oc.lidar.extrinsics.y),
        float(oc.lidar.extrinsics.z),
        float(oc.lidar.extrinsics.roll),
        float(oc.lidar.extrinsics.pitch),
        float(oc.lidar.extrinsics.yaw),
    )
    compact = _extract_lidar_compact(
        orch.lidar_points(),
        lidar_extrinsics=ext,
        vx=float(gt.vx),
        vy=float(gt.vy),
        yaw_rate=float(gt.yaw_rate),
        scan_duration_s=float(oc.control_dt_s),
    )
    # 1. Ground points in base_link must sit at z ~= 0.0 (not -0.35 m)
    ground_zs = [pt[2] for pt in compact if pt[4] == -1]
    assert len(ground_zs) >= 20
    assert abs(sum(ground_zs) / len(ground_zs)) < 0.02

    # 2. Every LiDAR cone cluster transformed by gt.pose into world must align with its GT cone!
    gt_cones = {int(c.id): (float(c.x), float(c.y)) for c in orch.live_cones()}
    cy, sy = math.cos(float(gt.pose.yaw)), math.sin(float(gt.pose.yaw))
    by_cid: dict[int, list[tuple[float, float, float]]] = {}
    for xb, yb, zb, _inten, cid in compact:
        if cid >= 0:
            wx = float(gt.pose.x) + xb * cy - yb * sy
            wy = float(gt.pose.y) + xb * sy + yb * cy
            by_cid.setdefault(int(cid), []).append((wx, wy, zb))

    assert len(by_cid) >= 4
    for cid, pts in by_cid.items():
        gx, gy = gt_cones[cid]
        mx = sum(p[0] for p in pts) / len(pts)
        my = sum(p[1] for p in pts) / len(pts)
        err = math.hypot(mx - gx, my - gy)
        # Small cone radius is 0.114 m and hits are on the front surface, so centroid error < 0.18 m
        assert err < 0.18, f"Cone {cid} LiDAR world centroid off by {err:.3f} m"
        assert min(p[2] for p in pts) >= -0.02 and max(p[2] for p in pts) <= 0.55


def test_fs_rollhoop_rig_and_weather_presets() -> None:
    cams = fs_rollhoop_stereo_rig(width=1280, height=720, baseline_m=0.24, optics="sun_glare")
    assert len(cams) == 2
    assert 1.1 <= cams[0].z <= 1.35  # True FS main roll hoop height
    assert abs((cams[1].y - cams[0].y) - 0.24) < 1e-6
    assert cams[0].post_process_profile == "FsdwSunFlare"
    assert cams[0].enable_postprocess_effects is True
    assert {"clean", "realistic_fs", "sun_glare", "rain_storm", "gopro", "dashcam"}.issubset(
        CAMERA_OPTICS_PRESETS.keys()
    )
    assert PREFERRED_FS_VEHICLE_BLUEPRINT == "static.prop.fsg_formula_car"
    assert {"barrier", "tent", "timing_gate", "timing_tripod", "pit_wall", "heras_fence", "grandstand", "cone_stack_blue"}.issubset(
        FSG_CLUTTER_BLUEPRINTS.keys()
    )
    assert {"LowSunGlare", "OvercastFSG", "EveningCloudy", "LightRainCloudy", "WetFSG", "RainFSG"}.issubset(
        CUSTOM_WEATHER_PRESETS.keys()
    )


def test_wall_collision_and_lidar_dropout_rain() -> None:
    import pytest

    try:
        from fsdw.runner import REPO_ROOT, _import_core, load_rules, load_vehicle_profile

        core = _import_core()
    except Exception:
        pytest.skip("_fsdw_core not compiled in this environment")

    rules, _ = load_rules(core, REPO_ROOT / "spec/examples/rules_fsg_2026.yaml", "acceleration")
    vp, sc, _ = load_vehicle_profile(core, REPO_ROOT / "spec/examples/vehicle_profile.yaml")

    track = core.Track()
    track.name = "wall-crash-test"
    track.discipline = "acceleration"
    track.start_pose = core.Pose6Dof()
    wall = core.StaticObstacle()
    wall.id, wall.name, wall.kind = 5, "test_barrier", "wall"
    wall.x, wall.y, wall.z = 8.0, 0.0, 0.0
    wall.length_x, wall.width_y, wall.height_z = 0.5, 4.0, 1.5
    track.obstacles = [wall]
    track.centerline = [core.Vec2(0.0, 0.0), core.Vec2(30.0, 0.0)]

    af = core.AutoFollowConfig()
    oc = core.OrchestratorConfig()
    oc.dynamics_backend = "single-track-mf"
    oc.drive_mode = core.DriveMode.MANUAL
    oc.lidar.enabled = True
    oc.start_immediately = True
    oc.seed = 7

    # Baseline clean LiDAR count vs dropout + rain clutter
    o_clean = core.Orchestrator(track, rules, vp, sc, af, oc)
    o_clean.step(core.ControlCommand())
    n_clean = len(o_clean.lidar_points())

    oc.lidar.dropout_prob = 0.40
    o_drop = core.Orchestrator(track, rules, vp, sc, af, oc)
    o_drop.step(core.ControlCommand())
    n_drop = len(o_drop.lidar_points())
    assert n_drop < n_clean * 0.75

    # Now drive into wall and assert ObstacleCollision + Emergency + EBS
    oc.lidar.dropout_prob = 0.0
    orch = core.Orchestrator(track, rules, vp, sc, af, oc)
    cmd = core.ControlCommand()
    cmd.longitudinal_mode = core.LongitudinalMode.ACCELERATION
    cmd.acceleration = 7.0
    saw_collision = False
    for _ in range(60):
        cmd.stamp = orch.sim_time()
        st = orch.step(cmd)
        if any(ev.type == core.RaceEventType.OBSTACLE_COLLISION for ev in st.new_events):
            saw_collision = True
        if orch.is_done():
            break
    assert saw_collision
    assert orch.race_summary().status == core.RaceStatus.EMERGENCY
    assert orch.race_summary().ebs_state == core.EbsState.ACTIVATED


def test_manual_drive_script_and_ebs_braking(tmp_path) -> None:
    import pytest

    from fsdw.drive import ManualControlState, apply_key_to_state, parse_drive_script, run_manual_drive

    st = ManualControlState()
    apply_key_to_state(st, "w")
    assert st.acceleration_m_s2 > 0.0
    apply_key_to_state(st, "a")
    assert st.steering_rad > 0.0
    apply_key_to_state(st, " ")
    assert st.ebs_triggered is True and st.brake == 1.0
    segs = parse_drive_script("0:2.0:0.0:8.0,2.0:5.0:0.0:-12.0:ebs")
    assert len(segs) == 2 and segs[1][4] is True

    try:
        from fsdw.runner import REPO_ROOT, _import_core

        _import_core()
    except Exception:
        pytest.skip("_fsdw_core not compiled in this environment")

    res = run_manual_drive(
        track_path=REPO_ROOT / "spec/examples/track_acceleration.yaml",
        rules_path=REPO_ROOT / "spec/examples/rules_fsg_2026.yaml",
        profile_path=REPO_ROOT / "spec/examples/vehicle_profile.yaml",
        out_dir=tmp_path / "ebs-test",
        dynamics_backend="open-car-dynamics",
        max_time_s=4.5,
        script="0.0:2.0:0.0:9.0,2.0:4.5:0.0:-12.0:ebs",
        realtime=False,
    )
    assert res["ebs_start_speed_m_s"] is not None and res["ebs_start_speed_m_s"] > 11.0
    assert res["ebs_stop_distance_m"] is not None and 2.0 < res["ebs_stop_distance_m"] < 12.0
    assert (tmp_path / "ebs-test" / "run.mcap").exists()


def test_weather_road_conditions_and_articulated_wheel_kinematics() -> None:
    import pytest

    from fsdw.carla_bridge import (
        _mat_mul,
        _rot_xyz_to_mat,
        ackermann_wheel_angles,
        compute_wheel_world_pose,
        resolve_weather_road_conditions,
    )

    dry = resolve_weather_road_conditions("ClearNoon")
    eve = resolve_weather_road_conditions("EveningCloudy")
    light = resolve_weather_road_conditions("LightRainCloudy")
    heavy = resolve_weather_road_conditions("RainFSG")
    assert dry["grip_scale"] > eve["grip_scale"] > light["grip_scale"] > heavy["grip_scale"]
    assert dry["rolling_resistance_scale"] <= eve["rolling_resistance_scale"] < light["rolling_resistance_scale"] < heavy["rolling_resistance_scale"]

    # Ackermann geometry: inner wheel turns tighter than outer wheel
    fl_l, fr_l = ackermann_wheel_angles(math.radians(20.0))
    assert fl_l > fr_l > 0.0
    fl_r, fr_r = ackermann_wheel_angles(math.radians(-20.0))
    assert fr_r < fl_r < 0.0 and abs(fl_r + fr_l) < 1e-9 and abs(fr_r + fl_l) < 1e-9

    # 3D wheel pose: exact rotation matrix match across full 360 deg spin (including exact +/-90 deg gimbal poles)
    for spin_deg in (0.0, 45.0, 90.0, 135.0, 180.0, 270.0, 315.0):
        for steer_deg in (-24.0, 0.0, 24.0):
            ego_r, ego_p, ego_y = 0.04, -0.02, 0.7
            pose = compute_wheel_world_pose(
                10.0, 2.0, 0.0, ego_r, ego_p, ego_y,
                (1.55, 0.61, 0.203),
                math.radians(steer_deg),
                math.radians(spin_deg),
            )
            r_expected = _mat_mul(
                _rot_xyz_to_mat(ego_r, ego_p, ego_y),
                _mat_mul(_rot_xyz_to_mat(0.0, 0.0, math.radians(steer_deg)), _rot_xyz_to_mat(0.0, math.radians(spin_deg), 0.0)),
            )
            # Convert CARLA pose back to FSDW ENU Euler angles
            r_actual = _rot_xyz_to_mat(
                math.radians(pose.roll_deg),
                -math.radians(pose.pitch_deg),
                -math.radians(pose.yaw_deg),
            )
            max_err = max(abs(r_expected[i][j] - r_actual[i][j]) for i in range(3) for j in range(3))
            assert max_err < 1e-9, f"Wheel matrix error {max_err} at spin={spin_deg}, steer={steer_deg}"

    # Live _fsdw_core OCD physics: heavy rain grip_scale=0.48 produces strictly longer braking distance than dry
    try:
        from fsdw.runner import REPO_ROOT, _import_core, load_rules, load_track, load_vehicle_profile

        core = _import_core()
    except Exception:
        pytest.skip("_fsdw_core not compiled in this environment")

    def _accel_and_brake(weather_name: str) -> tuple[float, float]:
        cond = resolve_weather_road_conditions(weather_name)
        track, track_raw = load_track(core, REPO_ROOT / "spec/examples/track_acceleration.yaml")
        rules, _ = load_rules(core, REPO_ROOT / "spec/examples/rules_fsg_2026.yaml", track_raw["discipline"])
        vp, sc, _ = load_vehicle_profile(core, REPO_ROOT / "spec/examples/vehicle_profile.yaml")
        vp.pacejka_d *= float(cond["grip_scale"])
        vp.pacejka_b *= float(cond["stiffness_scale"])
        vp.rolling_resistance *= float(cond["rolling_resistance_scale"])
        af = core.AutoFollowConfig()
        oc = core.OrchestratorConfig()
        oc.dynamics_backend = "open-car-dynamics"
        oc.drive_mode = core.DriveMode.MANUAL
        oc.start_immediately = True
        orch = core.Orchestrator(track, rules, vp, sc, af, oc)
        orch.reset(7)
        # Accelerate until exact same target speed (10.0 m/s), then slam full brakes
        cmd = core.ControlCommand()
        cmd.acceleration = 6.0
        for _ in range(150):
            cmd.stamp = orch.sim_time()
            st = orch.step(cmd)
            if st.ground_truth.vx >= 10.0:
                break
        t_reach = float(orch.sim_time())
        assert st.ground_truth.vx >= 9.9, f"{weather_name} failed to reach 10 m/s (got {st.ground_truth.vx:.2f})"
        x_start = st.ground_truth.pose.x
        cmd.acceleration = -14.0
        for _ in range(120):
            cmd.stamp = orch.sim_time()
            st = orch.step(cmd)
            if st.ground_truth.vx <= 0.2:
                break
        return t_reach, float(st.ground_truth.pose.x - x_start)

    t_dry, d_dry = _accel_and_brake("ClearNoon")
    t_rain, d_rain = _accel_and_brake("RainFSG")
    assert t_rain > t_dry * 1.3, f"Expected heavy rain 0-10 m/s ({t_rain:.2f} s) >> dry ({t_dry:.2f} s)"
    assert d_rain > d_dry * 1.4, f"Expected heavy rain braking ({d_rain:.2f} m) >> dry ({d_dry:.2f} m)"
