"""Unit and integration tests for metrics, MCAP reader, fsdw bench, and Gymnasium env."""

from __future__ import annotations

import json
import math
import time
from pathlib import Path

from fsdw.bench import run_benchmark_suite
from fsdw.gym_env import FsdwGymEnv, FsdwVecEnv
from fsdw.metrics import (
    compute_trajectory_metrics,
    evaluate_cone_frame,
    evaluate_mcap_run,
    hungarian_assignment,
    summarize_perception,
    summarize_trackdrive_laps,
)
from fsdw.runner import REPO_ROOT


def test_hungarian_and_cone_matching_color_errors() -> None:
    # Optimal assignment sanity check
    pairs = hungarian_assignment([[10.0, 1.0], [2.0, 9.0]])
    assert sorted(pairs) == [(0, 1), (1, 0)]

    gt = [
        {"x": 5.0, "y": 1.5, "color": "blue"},
        {"x": 15.0, "y": -1.5, "color": "yellow"},
        {"x": 22.0, "y": 1.5, "color": "blue"},
    ]
    det = [
        {"x": 5.1, "y": 1.5, "color": "blue"},     # TP in 0_10m (0.1 m error)
        {"x": 15.2, "y": -1.5, "color": "blue"},   # Spatial match in 10_20m, WRONG color -> color_error
        {"x": 8.0, "y": 4.0, "color": "yellow"},   # FP outside gate in 0_10m
    ]
    frame = evaluate_cone_frame(det, gt, gate_m=1.0)
    assert frame["tp"] == 1
    assert frame["spatial_matches"] == 2
    assert frame["color_errors"] == 1
    assert frame["fp"] == 2  # 1 unmatched det + 1 wrong color
    assert frame["fn"] == 2  # 1 missed gt (22m) + 1 wrong color

    summary = summarize_perception([frame])
    assert abs(summary["color_accuracy"] - 0.5) < 1e-6
    assert summary["by_range"]["0_10m"]["tp"] == 1
    assert summary["by_range"]["10_20m"]["color_errors"] == 1
    assert summary["by_range"]["20m_plus"]["fn"] == 1


def test_trajectory_ate_rpe_and_nees_policy() -> None:
    gt = [{"x": float(i), "y": 0.0, "yaw": 0.0} for i in range(20)]
    # 1. No covariance published -> NEES MUST be None / "unavailable", NEVER 0.0
    est_no_cov = [{"x": float(i) + 0.2, "y": 0.0, "yaw": 0.05} for i in range(20)]
    m_no_cov = compute_trajectory_metrics(est_no_cov, gt, rpe_step=5)
    assert abs(m_no_cov["ate_rmse_m"] - 0.2) < 1e-6
    assert abs(m_no_cov["rpe_trans_rmse_m"]) < 1e-6  # constant offset cancels in RPE
    assert m_no_cov["nees_mean"] is None
    assert m_no_cov["nees_status"] == "unavailable"

    # 2. Zero covariance -> still unavailable
    est_zero_cov = [{"x": float(i) + 0.2, "y": 0.0, "yaw": 0.0, "covariance_xy": [0, 0, 0, 0]} for i in range(5)]
    m_zero = compute_trajectory_metrics(est_zero_cov, gt[:5])
    assert m_zero["nees_mean"] is None

    # 3. Positive-definite diag(0.04, 0.04) with dx=0.2, dy=0 -> NEES = 0.04 / 0.04 = 1.0
    est_cov = [{"x": float(i) + 0.2, "y": 0.0, "yaw": 0.0, "covariance_xy": [0.04, 0.0, 0.0, 0.04]} for i in range(5)]
    m_cov = compute_trajectory_metrics(est_cov, gt[:5])
    assert m_cov["nees_status"] == "available"
    assert abs(m_cov["nees_mean"] - 1.0) < 1e-6


def test_trackdrive_exploration_vs_racing_lap_split() -> None:
    laps = [
        {"lap_number": 1, "is_exploration_lap": True, "lap_time": 28.0, "cones_hit": 1, "off_course_count": 0, "penalty_time": 2.0},
        {"lap_number": 2, "is_exploration_lap": False, "lap_time": 21.0, "cones_hit": 0, "off_course_count": 0, "penalty_time": 0.0},
        {"lap_number": 3, "is_exploration_lap": False, "lap_time": 19.0, "cones_hit": 0, "off_course_count": 0, "penalty_time": 0.0},
    ]
    split = summarize_trackdrive_laps(laps)
    assert split["exploration_lap"]["lap_time_s"] == 28.0
    assert split["racing_laps"]["count"] == 2
    assert abs(split["racing_laps"]["mean_time_s"] - 20.0) < 1e-6
    assert abs(split["racing_laps"]["best_time_s"] - 19.0) < 1e-6


def test_gym_env_determinism_and_throughput() -> None:
    for obs_mode in ("state", "cone_map", "mock_perception"):
        e1 = FsdwGymEnv(discipline="trackdrive", obs=obs_mode, track="random", seed=17, max_steps=100)
        e2 = FsdwGymEnv(discipline="trackdrive", obs=obs_mode, track="random", seed=17, max_steps=100)
        o1, inf1 = e1.reset(seed=17)
        o2, inf2 = e2.reset(seed=17)
        assert inf1["track"] == inf2["track"]
        assert list(o1) == list(o2)

        for _ in range(15):
            o1, r1, te1, tr1, _ = e1.step([0.05, 4.0])
            o2, r2, te2, tr2, _ = e2.step([0.05, 4.0])
            assert list(o1) == list(o2)
            assert r1 == r2 and te1 == te2 and tr1 == tr2

    # Vectorized throughput check (4 parallel C++20 orchestrators)
    vec = FsdwVecEnv(num_envs=4, discipline="trackdrive", obs="cone_map", track="default", seed=7)
    vec.reset(seed=7)
    t0 = time.perf_counter()
    n_iters = 250  # 1,000 env steps = 50,000 1 kHz dynamics substeps
    actions = [[0.0, 5.0]] * 4
    for _ in range(n_iters):
        vec.step(actions)
    elapsed = time.perf_counter() - t0
    steps_per_s = (n_iters * 4) / max(1e-6, elapsed)
    assert steps_per_s > 500.0, f"Expected fast C++20 RL throughput, got {steps_per_s:.1f} steps/s"
    print(f"FsdwVecEnv throughput: {steps_per_s:.0f} env steps/s ({steps_per_s * 50:.0f} dynamics substeps/s)")


def test_bench_suite_and_mcap_eval(tmp_path: Path) -> None:
    report = run_benchmark_suite(
        rules_path=REPO_ROOT / "spec/examples/rules_fsg_2026.yaml",
        profile_path=REPO_ROOT / "spec/examples/vehicle_profile.yaml",
        output_dir=tmp_path,
        seed=7,
        suite_id="bench-test",
    )
    assert Path(report["summary_json"]).exists()
    assert Path(report["report_html"]).exists()
    assert len(report["disciplines"]) == 3
    by_disc = {d["discipline"]: d for d in report["disciplines"]}
    assert by_disc["acceleration"]["summary"]["status"] == "FINISHED"
    assert by_disc["skidpad"]["summary"]["status"] == "FINISHED"
    assert by_disc["trackdrive"]["summary"]["status"] == "FINISHED"
    assert by_disc["trackdrive"]["summary"]["current_lap"] == 10
    assert by_disc["trackdrive"]["metrics"]["laps"]["exploration_lap"] is not None
    assert by_disc["trackdrive"]["metrics"]["laps"]["racing_laps"]["count"] == 9
    assert report["total_score"] > 300.0

    # Round-trip MCAP evaluation & official mcap zstd chunk check
    from mcap.reader import make_reader

    td_mcap = Path(by_disc["trackdrive"]["run_dir"]) / "run.mcap"
    with td_mcap.open("rb") as fp:
        summary = make_reader(fp).get_summary()
        assert summary is not None
        assert summary.statistics is not None
        assert summary.statistics.chunk_count >= 1
        assert summary.chunk_indexes[0].compression == "zstd"
    ev = evaluate_mcap_run(td_mcap)
    assert ev["samples"] > 100
    assert ev["laps"]["total_laps"] == 10
    assert ev["estimation"]["nees_status"] == "unavailable"
    assert ev["estimation"]["nees_mean"] is None
    assert json.loads((Path(by_disc["trackdrive"]["run_dir"]) / "metrics.json").read_text())["samples"] == ev["samples"]
