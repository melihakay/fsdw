"""Tests for Phase 4 RL policy training, portable NumPy export, and stack-parity benchmarking."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")

from fsdw.rl import FEATURE_DIM, NumpyMlpPolicy, extract_cone_features, make_policy_controller  # noqa: E402
from fsdw.runner import REPO_ROOT, run_simulation  # noqa: E402


def test_cone_feature_extractor_shape_and_bounds() -> None:
    # Build synthetic 52-dim cone_map obs: ego moving 10 m/s with blue left (+1.75) & yellow right (-1.75)
    raw = np.zeros(52, dtype=np.float32)
    raw[0] = 10.0
    cones = [
        (4.0, 1.75, 0.25),   # blue (id=1 -> 1/4=0.25)
        (4.0, -1.75, 0.50),  # yellow (id=2 -> 2/4=0.50)
        (9.0, 2.25, 0.25),   # blue curving left
        (9.0, -1.25, 0.50),  # yellow curving left
        (15.0, 3.0, 0.25),
        (15.0, -0.5, 0.50),
    ]
    for i, (lx, ly, col) in enumerate(cones):
        raw[4 + 3 * i] = lx
        raw[4 + 3 * i + 1] = ly
        raw[4 + 3 * i + 2] = col

    feat = extract_cone_features(raw)
    assert feat.shape == (FEATURE_DIM,)
    assert np.all(np.isfinite(feat))
    assert np.all(feat >= -2.5) and np.all(feat <= 2.5)
    # Midpoint at bin 2 (6..12 m) should have positive lateral offset (curving left)
    assert feat[26] > 0.0


def test_ppo_smoke_train_export_and_controller_parity(tmp_path: Path) -> None:
    pytest.importorskip("gymnasium")
    pytest.importorskip("stable_baselines3")
    pytest.importorskip("torch")

    from fsdw.rl import eval_policy, train_ppo_policy

    model_zip = tmp_path / "smoke_ppo.zip"
    res = train_ppo_policy(
        out_path=model_zip,
        timesteps=512,
        bc_epochs=15,
        seed=7,
        n_envs=2,
        dynamics="single-track-mf",
        track="default",
    )

    assert Path(res["model_zip"]).exists()
    assert Path(res["model_npz"]).exists()
    assert Path(res["metadata_json"]).exists()
    meta = json.loads(Path(res["metadata_json"]).read_text(encoding="utf-8"))
    assert meta["algorithm"] == "PPO"
    assert meta["feature_dim"] == FEATURE_DIM

    # Verify zero-PyTorch NumpyMlpPolicy produces identical deterministic actions to SB3 model
    from stable_baselines3 import PPO

    sb3 = PPO.load(str(model_zip), device="cpu")
    np_pol = NumpyMlpPolicy(Path(res["model_npz"]))
    sample_obs = np.zeros(FEATURE_DIM, dtype=np.float32)
    sample_obs[0] = 0.5
    act_sb3 = np.clip(sb3.predict(sample_obs, deterministic=True)[0], np_pol.act_low, np_pol.act_high)
    act_np = np_pol.predict(sample_obs)
    assert np.allclose(act_sb3, act_np, atol=1e-4)

    # Verify eval_policy and stack-parity run_simulation with controller=make_policy_controller(...)
    ev = eval_policy(Path(res["model_npz"]), episodes=1, max_steps=200, seed=7)
    assert len(ev["episodes"]) == 1
    assert ev["episodes"][0]["progress"] > 0.0

    sim_res = run_simulation(
        track_path=REPO_ROOT / "spec/examples/track_acceleration.yaml",
        rules_path=REPO_ROOT / "spec/examples/rules_fsg_2026.yaml",
        profile_path=REPO_ROOT / "spec/examples/vehicle_profile.yaml",
        output_dir=tmp_path / "rl_runs",
        seed=7,
        max_sim_time_s=12.0,
        run_id="r-rl-smoke-accel",
        dynamics_backend="single-track-mf",
        stack_name="fsdw-rl-ppo",
        controller=make_policy_controller(Path(res["model_npz"])),
    )
    assert sim_res["metadata_obj"]["stack"]["name"] == "fsdw-rl-ppo"
    assert sim_res["metadata_obj"]["drive_mode"] == "autonomous"
    assert sim_res["summary"]["status"] == "FINISHED"
    assert sim_res["summary"]["cones_hit"] == 0
