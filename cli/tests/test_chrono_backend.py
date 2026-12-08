"""Tests for the Project Chrono (Chrono::Vehicle) multi-body dynamics backend."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from fsdw.runner import REPO_ROOT, _import_core, run_simulation


def test_available_dynamics_backends_exposed() -> None:
    core = _import_core()
    backends = core.available_dynamics_backends()
    assert "single-track-mf" in backends
    assert "chrono-vehicle" in backends


def test_chrono_vehicle_acceleration_run(tmp_path: Path) -> None:
    core = _import_core()
    if "chrono-vehicle" not in core.available_dynamics_backends():
        pytest.skip("Chrono::Vehicle backend not compiled")

    res = run_simulation(
        track_path=REPO_ROOT / "spec/examples/track_acceleration.yaml",
        rules_path=REPO_ROOT / "spec/examples/rules_fsg_2026.yaml",
        profile_path=REPO_ROOT / "spec/examples/vehicle_profile.yaml",
        output_dir=tmp_path,
        seed=42,
        run_id="chrono-accel-test",
        dynamics_backend="chrono-vehicle",
        target_speed=18.0,
    )
    assert Path(res["mcap"]).exists()
    meta = json.loads(Path(res["metadata"]).read_text())
    assert meta["simulator"]["dynamics"] == "chrono-vehicle"
    assert res["summary"]["status"] == "FINISHED"
    assert res["summary"]["cones_hit"] == 0
    assert 3.0 < float(res["summary"]["elapsed_time"]) < 10.0


def test_chrono_vehicle_trackdrive_lap(tmp_path: Path) -> None:
    core = _import_core()
    if "chrono-vehicle" not in core.available_dynamics_backends():
        pytest.skip("Chrono::Vehicle backend not compiled")

    res = run_simulation(
        track_path=REPO_ROOT / "spec/examples/track_trackdrive.yaml",
        rules_path=REPO_ROOT / "spec/examples/rules_fsg_2026.yaml",
        profile_path=REPO_ROOT / "spec/examples/vehicle_profile.yaml",
        output_dir=tmp_path,
        seed=42,
        run_id="chrono-trackdrive-test",
        dynamics_backend="chrono-vehicle",
        target_speed=13.0,
        max_sim_time_s=35.0,
    )
    assert Path(res["mcap"]).exists()
    assert res["summary"]["current_lap"] >= 1
    assert res["summary"]["cones_hit"] == 0
