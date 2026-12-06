"""Tests for Hockenheimring FSD race environment generator, LiDAR lockstep, and non-track cone scoring."""

from __future__ import annotations

import yaml

from fsdw.envgen import build_race_environment
from fsdw.runner import REPO_ROOT, _import_core, load_rules, load_track, load_vehicle_profile, track_from_dict


def _load_example(name: str) -> dict:
    return yaml.safe_load((REPO_ROOT / "spec/examples" / name).read_text(encoding="utf-8"))


def test_hockenheim_easy_vs_hard_invariants() -> None:
    base = _load_example("track_trackdrive.yaml")
    easy = build_race_environment(base, venue="hockenheim_fsg", difficulty="easy", seed=7)
    hard = build_race_environment(base, venue="hockenheim_fsg", difficulty="hard", seed=7)
    clean = build_race_environment(base, venue="clean", difficulty="easy", seed=7)

    assert easy["environment"]["venue"] == "hockenheim_fsg"
    assert easy["environment"]["difficulty"] == "easy"
    assert len(clean.get("clutter", [])) == len(base.get("clutter", []))

    for env in (easy, hard):
        kinds = {c["kind"] for c in env["clutter"]}
        # Strict FSD rules: NO overhead timing gantry, NO marshals on track!
        assert "timing_gate" not in kinds
        assert "marshal" not in kinds
        assert "timing_tripod" in kinds
        assert "pit_wall" in kinds
        assert "heras_fence" in kinds
        assert "grandstand" in kinds
        assert "spectator" in kinds
        assert "tree_pine" in kinds or "tree_maple" in kinds
        assert any(k.startswith("cone_stack_") for k in kinds)
        assert "cone_spare_upright" in kinds

        # Active track cones list must remain untouched
        assert len(env["cones"]) == len(base["cones"])

        # Spectators must strictly be behind the South pit wall & Heras catch fence
        pit_y = min(c["y"] for c in env["clutter"] if c["kind"] == "pit_wall")
        fence_y = min(c["y"] for c in env["clutter"] if c["kind"] == "heras_fence" and c["y"] < pit_y)
        for sp in (c for c in env["clutter"] if c["kind"] == "spectator"):
            assert sp["y"] < fence_y - 0.5, f"Spectator {sp} not behind catch fence y={fence_y}"

        # Every generated clutter prop must have a matching LiDAR-only StaticObstacle
        gen_obs = [o for o in env["obstacles"] if o.get("render_in_carla") is False]
        assert len(gen_obs) == len(env["clutter"])

        # Non-track cones must be non-collidable in obstacles[]
        nt_obs = [o for o in gen_obs if o["kind"] in ("cone_stack", "cone_spare")]
        assert len(nt_obs) >= 6
        assert all(o["collidable"] is False for o in nt_obs)

        # Solid perimeter objects must remain collidable
        wall_obs = [o for o in gen_obs if o["kind"] in ("wall", "fence", "tripod", "grandstand")]
        assert len(wall_obs) > 10
        assert all(o["collidable"] is True for o in wall_obs)

        # Chalk lines present on trackdrive
        mark_kinds = {m["kind"] for m in env["ground_marks"]}
        assert "chalk_timing" in mark_kinds
        assert "chalk_keepout" in mark_kinds
        assert "chalk_limit" in mark_kinds
        assert "skid_mark" in mark_kinds
        assert "tar_seam" in mark_kinds

    # Hard mode adds knocked non-track cones, shipping containers, patches, drain grates & more marks
    hard_kinds = {c["kind"] for c in hard["clutter"]}
    hard_marks = {m["kind"] for m in hard["ground_marks"]}
    assert "cone_spare_knocked" in hard_kinds
    assert "shipping_container_blue" in hard_kinds
    assert "shipping_container_orange" in hard_kinds
    assert "asphalt_patch" in hard_marks
    assert "drain_grate" in hard_marks
    assert "legacy_chalk" in hard_marks
    assert len(hard["clutter"]) > len(easy["clutter"])
    assert len(hard["ground_marks"]) > len(easy["ground_marks"])

    # FSG rules: NO track-limit chalk lines on Acceleration (timing chalk still present!)
    accel_env = build_race_environment(_load_example("track_acceleration.yaml"), venue="hockenheim_fsg", difficulty="easy")
    accel_marks = {m["kind"] for m in accel_env["ground_marks"]}
    assert "chalk_timing" in accel_marks
    assert "chalk_limit" not in accel_marks


def test_lidar_sees_nontrack_cones_without_triggering_hits() -> None:
    """Prove non-track cones appear in C++20 LiDAR point clouds AND never trigger ConeHit or ObstacleCollision."""
    core = _import_core()
    _base_t, base_raw = load_track(core, REPO_ROOT / "spec/examples/track_acceleration.yaml")
    env_raw = build_race_environment(base_raw, venue="hockenheim_fsg", difficulty="easy", seed=5)

    # Inject a non-track stacked cone directly ahead of the car at x=12.0, y=0.0 (collidable=False)
    env_raw["obstacles"].append(
        {
            "id": 9999,
            "name": "test_nontrack_stack_ahead",
            "kind": "cone_stack",
            "x": 12.0,
            "y": 0.0,
            "z": 0.0,
            "yaw": 0.0,
            "length_x": 0.28,
            "width_y": 0.28,
            "height_z": 0.85,
            "reflectivity": 200.0,
            "collidable": False,
            "render_in_carla": False,
        }
    )

    track = track_from_dict(core, env_raw)
    rules, _ = load_rules(core, REPO_ROOT / "spec/examples/rules_fsg_2026.yaml", "acceleration")
    vp, sensor_cfg, _ = load_vehicle_profile(core, REPO_ROOT / "spec/examples/vehicle_profile.yaml")

    af = core.AutoFollowConfig()
    af.target_speed_m_s = 12.0
    oc = core.OrchestratorConfig()
    oc.dynamics_backend = "open-car-dynamics"
    oc.clock_mode = core.ClockMode.STEP_SYNCED
    oc.drive_mode = core.DriveMode.AUTO_FOLLOW
    oc.lidar.enabled = True
    oc.lidar.dropout_prob = 0.0
    oc.lidar.rain_clutter_prob = 0.0
    oc.start_immediately = True

    orch = core.Orchestrator(track, rules, vp, sensor_cfg, af, oc)
    orch.reset(5)

    saw_nontrack_cone_in_lidar = False
    saw_env_obstacles_in_lidar = False
    passed_through_x12 = False
    all_events = []

    for _ in range(80):
        st = orch.step()
        all_events.extend(st.new_events)
        gx = float(st.ground_truth.pose.x)
        if gx > 13.5:
            passed_through_x12 = True
        for pt in orch.lidar_points():
            if int(pt.cone_id) == -2:
                saw_env_obstacles_in_lidar = True
                # Before car reaches x=12, check for points directly in front at local y near 0
                if gx < 10.0 and abs(float(pt.y)) < 0.30 and -0.35 < float(pt.z) < 0.70:
                    lx_world = gx + 1.65 + float(pt.x)
                    if abs(lx_world - 12.0) < 0.60:
                        saw_nontrack_cone_in_lidar = True

    summary = orch.race_summary()
    assert saw_env_obstacles_in_lidar, "Expected C++20 LiDAR to return points from Hockenheimring environment obstacles"
    assert saw_nontrack_cone_in_lidar, "Expected C++20 LiDAR to detect the non-track stacked cone ahead"
    assert passed_through_x12, "Vehicle should have driven right through x=12.0"
    assert summary.cones_hit == 0, f"Non-track cone must NOT trigger ConeHit, got {summary.cones_hit}"
    assert summary.status != core.RaceStatus.EMERGENCY, "Non-track cone must NOT trigger ObstacleCollision Emergency"
    assert not any(ev.type in (core.RaceEventType.CONE_HIT, core.RaceEventType.OBSTACLE_COLLISION) for ev in all_events)


def test_rerun_viewer_wheels_steer_dynamically_and_hides_gt_obstacles(tmp_path) -> None:
    """Verify Rerun 3D never shadows dynamic wheel steering with static Transform3D,
    hides GT environment obstacle boxes, and renders GT cones with reduced opacity."""
    import rerun as rr
    from fsdw.rerun_viewer import RerunRunLogger

    logged: list[tuple[str, object, bool]] = []
    orig_log = rr.RecordingStream.log

    def _spy_log(self, entity_path, entity, *args, static=False, **kwargs):
        logged.append((str(entity_path), entity, bool(static)))
        return orig_log(self, entity_path, entity, *args, static=static, **kwargs)

    rr.RecordingStream.log = _spy_log  # type: ignore[method-assign]
    try:
        env_track = build_race_environment(_load_example("track_trackdrive.yaml"), venue="hockenheim_fsg", difficulty="hard")
        logger = RerunRunLogger(run_id="test-run", rrd_path=tmp_path / "test.rrd", track_raw=env_track)

        # CRITICAL: No static=True Transform3D on wheels (Rerun static overrides temporal!)
        static_wheel_tfs = [
            (p, e) for p, e, st in logged
            if st and p.startswith("world/vehicle/wheels/") and isinstance(e, rr.Transform3D)
        ]
        assert not static_wheel_tfs, f"Static wheel Transform3D would freeze dynamic steering: {static_wheel_tfs}"

        # Track logging: GT cones only (with reduced opacity), NO GT obstacles or ground_marks
        paths = [p for p, _e, _st in logged]
        assert "world/track/obstacles" not in paths
        assert "world/track/ground_marks" not in paths
        cone_logs = [(p, e) for p, e, _st in logged if p.startswith("world/track/cones/")]
        assert len(cone_logs) >= 2

        # Dynamic wheel steering logs non-static Transform3D on FL & FR
        logged.clear()
        logger.set_time(0.5)
        logger.log_control({"steering_angle": 0.35, "acceleration": 2.0})
        fl_tfs = [e for p, e, st in logged if not st and p == "world/vehicle/wheels/fl" and isinstance(e, rr.Transform3D)]
        fr_tfs = [e for p, e, st in logged if not st and p == "world/vehicle/wheels/fr" and isinstance(e, rr.Transform3D)]
        assert len(fl_tfs) == 1 and len(fr_tfs) == 1
        logger.flush()
    finally:
        rr.RecordingStream.log = orig_log  # type: ignore[method-assign]

