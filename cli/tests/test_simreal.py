"""Tests for Phase 3 Sim-vs-Real comparison pipeline (`cli/fsdw/simreal.py`)."""

from __future__ import annotations

import json
import math
from pathlib import Path

from fsdw.cli import main as fsdw_main
from fsdw.mcap_reader import McapReader
from fsdw.runner import REPO_ROOT
from fsdw.simreal import (
    ks_statistic,
    make_synthetic_vehicle_run,
    run_sim_vs_real,
    twin_from_layout,
    twin_from_slam_map,
    wasserstein_1,
)


def _assert_simreal_contract(report: dict) -> None:
    expected_top = {
        "vehicle_run_id",
        "twin_run_id",
        "replay_run_id",
        "twin_source",
        "circular_flags",
        "track",
        "discipline",
        "stack",
        "stack_level",
        "trajectory",
        "shift_statistics",
        "replay",
        "created_at",
    }
    assert expected_top.issubset(report.keys())
    assert report["twin_source"] in ("layout", "slam_map")
    assert isinstance(report["circular_flags"], list)
    assert "name" in report["stack"] and "git_sha" in report["stack"]

    for metric_key in ("elapsed_time_s", "corrected_time_s", "best_lap_s", "cones_hit", "off_course"):
        entry = report["stack_level"][metric_key]
        assert set(entry.keys()) == {"real", "sim", "delta"}

    tr = report["trajectory"]
    assert tr["mean_lateral_deviation_m"] >= 0.0
    assert tr["max_lateral_deviation_m"] >= tr["mean_lateral_deviation_m"]
    assert tr["speed_profile_rmse_m_s"] >= 0.0

    assert "vx_m_s" in report["shift_statistics"]
    assert "steering_angle_rad" in report["shift_statistics"]
    for sig_stats in report["shift_statistics"].values():
        assert 0.0 <= sig_stats["ks_statistic"] <= 1.0
        assert sig_stats["wasserstein_1"] >= 0.0
        assert math.isfinite(sig_stats["real_mean"])
        assert math.isfinite(sig_stats["sim_mean"])


def test_ks_and_wasserstein_exact_values() -> None:
    a = [1.0, 2.0, 3.0, 4.0]
    assert ks_statistic(a, a) == 0.0
    assert wasserstein_1(a, a) == 0.0

    b = [11.0, 12.0, 13.0, 14.0]
    assert math.isclose(ks_statistic(a, b), 1.0, abs_tol=1e-9)
    assert math.isclose(wasserstein_1(a, b), 10.0, abs_tol=1e-9)

    # Partial overlap: [0, 1] vs [0.5, 1.5] -> W1 == 0.5, KS == 0.5
    assert math.isclose(ks_statistic([0.0, 1.0], [0.5, 1.5]), 0.5, abs_tol=1e-9)
    assert math.isclose(wasserstein_1([0.0, 1.0], [0.5, 1.5]), 0.5, abs_tol=1e-9)


def test_layout_and_slam_twin_end_to_end(tmp_path: Path) -> None:
    track_path = REPO_ROOT / "spec/examples/track_acceleration.yaml"

    # 1. Twin from known layout
    layout_dict, layout_flags = twin_from_layout(track_path, output_path=tmp_path / "layout_twin.yaml")
    assert layout_flags == []
    assert (tmp_path / "layout_twin.yaml").exists()
    assert len(layout_dict["cones"]) >= 4

    # 2. Build synthetic vehicle run (no /fsdw/ground_truth/*, includes /fsdw/mapping/cones)
    veh_dir = make_synthetic_vehicle_run(
        track_path=track_path,
        output_dir=tmp_path / "veh_root",
        run_id="v-test-accel",
        seed=55,
        target_speed=12.0,
        max_sim_time_s=12.0,
        include_slam_map=True,
        dynamics_backend="single-track-mf",
    )
    meta = json.loads((veh_dir / "run_metadata.json").read_text(encoding="utf-8"))
    assert meta["source"] == "vehicle"
    topics = {ch["topic"] for ch in McapReader(veh_dir / "run.mcap").channels.values()}
    assert "/fsdw/estimation/odometry" in topics
    assert "/fsdw/mapping/cones" in topics
    assert "/fsdw/ground_truth/odometry" not in topics

    # 3. Run Sim-vs-Real using known layout
    out_layout = tmp_path / "cmp_layout"
    rep_layout = run_sim_vs_real(
        vehicle_run_dir=veh_dir,
        output_dir=out_layout,
        track_layout=track_path,
        dynamics_backend="single-track-mf",
        max_sim_time_s=12.0,
        target_speed=14.0,
    )
    _assert_simreal_contract(rep_layout)
    assert rep_layout["twin_source"] == "layout"
    assert rep_layout["circular_flags"] == []
    assert rep_layout["track"] != "unknown-track"
    assert rep_layout["discipline"] == "acceleration"
    assert (out_layout / "simreal.json").exists()
    assert "position_rmse_m" in rep_layout["replay"]
    assert rep_layout["replay"]["position_rmse_m"] < 2.0

    # 4. Run Sim-vs-Real using SLAM cone map (no layout passed)
    slam_track, slam_flags = twin_from_slam_map(veh_dir / "run.mcap", discipline="acceleration")
    assert slam_track["source"] == "slam_map"
    assert len(slam_flags) >= 1 and "circular" in slam_flags[0].lower()

    out_slam = tmp_path / "cmp_slam"
    rep_slam = run_sim_vs_real(
        vehicle_run_dir=veh_dir,
        output_dir=out_slam,
        track_layout=None,
        dynamics_backend="single-track-mf",
        max_sim_time_s=12.0,
        target_speed=14.0,
    )
    _assert_simreal_contract(rep_slam)
    assert rep_slam["twin_source"] == "slam_map"
    assert len(rep_slam["circular_flags"]) >= 1
    assert (out_slam / "twin_track.yaml").exists()
    assert (out_slam / "simreal.json").exists()


def test_cli_simreal_demo(tmp_path: Path) -> None:
    out_dir = tmp_path / "cli_demo"
    rc = fsdw_main(
        [
            "simreal",
            "demo",
            "--track",
            str(REPO_ROOT / "spec/examples/track_acceleration.yaml"),
            "--out",
            str(out_dir),
            "--dynamics",
            "single-track-mf",
            "--max-time",
            "12",
        ]
    )
    assert rc == 0
    saved = json.loads((out_dir / "simreal.json").read_text(encoding="utf-8"))
    _assert_simreal_contract(saved)
    assert saved["twin_source"] == "layout"


def test_ocd_four_wheel_speeds_balanced_and_vehicle_rrd_moves(tmp_path: Path) -> None:
    """Regression: OCD 4WD wheel speeds must stay physically balanced (no rear wheelspin
    explosion squashing front wheel traces), and Rerun .rrd export must animate vehicle runs
    that only have /fsdw/estimation/odometry (no ground_truth/odometry)."""
    import pytest

    from fsdw.runner import run_simulation

    track_path = REPO_ROOT / "spec/examples/track_acceleration.yaml"
    sim_res = run_simulation(
        track_path=track_path,
        rules_path=REPO_ROOT / "spec/examples/rules_fsg_2026.yaml",
        profile_path=REPO_ROOT / "spec/examples/vehicle_profile.yaml",
        output_dir=tmp_path,
        seed=7,
        target_speed=16.0,
        run_id="r-ocd-wheels-check",
        dynamics_backend="open-car-dynamics",
    )
    by_topic = McapReader(Path(sim_res["mcap"])).read_by_topic()
    wheels = [m for _, m in by_topic["/fsdw/vehicle/wheel_speeds"]]
    odom = [m for _, m in by_topic["/fsdw/ground_truth/odometry"]]
    assert len(wheels) > 40

    # Check mid-run samples where car is moving > 5 m/s:
    # RWD front wheels roll freely near vx/r, and rear wheels never explode into runaway slip.
    checked = 0
    for w, o in zip(wheels, odom):
        vx = float(o["vx"])
        if vx < 5.0:
            continue
        checked += 1
        w_free = vx / 0.203
        for corner in ("fl", "fr"):
            val = float(w[corner])
            assert 0.70 * w_free <= val <= 1.25 * w_free, (
                f"Front wheel '{corner}' out of free-rolling range at vx={vx:.2f}: "
                f"w={val:.2f} vs w_free={w_free:.2f} (all={w})"
            )
        for corner in ("rl", "rr"):
            val = float(w[corner])
            assert 0.0 <= val <= 1.40 * w_free, (
                f"Rear wheel '{corner}' exceeded RWD traction limit at vx={vx:.2f}: "
                f"w={val:.2f} vs w_free={w_free:.2f} (all={w})"
            )
    assert checked >= 20

    # Verify vehicle run RRD export includes /world/vehicle transform & speed_mps
    pytest.importorskip("rerun")
    from fsdw.rerun_viewer import export_run_to_rrd

    veh_dir = make_synthetic_vehicle_run(
        track_path=track_path,
        output_dir=tmp_path,
        run_id="v-rrd-motion-check",
        seed=11,
        target_speed=12.0,
        max_sim_time_s=8.0,
        dynamics_backend="open-car-dynamics",
    )
    rrd_path = export_run_to_rrd(veh_dir)
    assert rrd_path.exists() and rrd_path.stat().st_size > 2000
    raw_bytes = rrd_path.read_bytes()
    assert b"/world/vehicle" in raw_bytes
    assert b"/telemetry/motion/speed_mps" in raw_bytes
