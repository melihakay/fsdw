"""Phase 4 Reinforcement Learning training, portable policy export, and benchmark parity (`fsdw rl`).

Trains a Stable-Baselines3 PPO policy in-process on the C++20 Gymnasium environment
(`fsdw/Trackdrive-v0`, zero ROS 2 overhead), exports both the SB3 `.zip` checkpoint and
a zero-PyTorch pure-NumPy `.npz` MLP policy, and wraps it behind the exact same
controller/stack interface used by `fsdw run` and `fsdw bench`.

CLI integration (auto-registered via `fsdw.cli._register_plugins`):
  - `fsdw rl train --out runs/models/ppo_trackdrive.zip --timesteps 25000`
  - `fsdw rl eval --model runs/models/ppo_trackdrive.zip --episodes 3`
  - `fsdw rl bench --model runs/models/ppo_trackdrive.zip --suite-id bench-rl-ppo`
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import math
from pathlib import Path
from typing import Any, Callable

import numpy as np

from fsdw.bench import run_benchmark_suite
from fsdw.gym_env import FsdwGymEnv, register_gym_envs
from fsdw.runner import REPO_ROOT, _git_sha, _import_core, load_rules, load_track, load_vehicle_profile, run_simulation
from fsdw.trackgen import generate_track, track_dict_to_core


# ---------------------------------------------------------------------------
# Permutation-invariant local cone-corridor feature extractor (52 -> 31 dims)
# ---------------------------------------------------------------------------

FEATURE_DIM = 31


def encode_cone_map_raw(orch: Any, step_out: Any, max_cones: int = 16) -> np.ndarray:
    """Build the exact 52-dim `cone_map` observation vector from `_fsdw_core.Orchestrator`."""
    gt = step_out.ground_truth
    vec: list[float] = [
        float(gt.vx),
        float(gt.vy),
        float(gt.yaw_rate),
        float(gt.wheels.steering_angle),
    ]
    cos_y = math.cos(-gt.pose.yaw)
    sin_y = math.sin(-gt.pose.yaw)
    local_cones: list[tuple[float, float, float, float]] = []
    for c in orch.live_cones():
        if c.knocked_over:
            continue
        dx = float(c.x) - float(gt.pose.x)
        dy = float(c.y) - float(gt.pose.y)
        lx = dx * cos_y - dy * sin_y
        ly = dx * sin_y + dy * cos_y
        if lx < -1.0:
            continue
        r = math.hypot(lx, ly)
        if r <= 25.0:
            local_cones.append((r, lx, ly, float(int(c.color)) / 4.0))
    local_cones.sort(key=lambda item: item[0])
    for item in local_cones[:max_cones]:
        vec.extend([item[1], item[2], item[3]])
    target_dim = 4 + 3 * max_cones
    while len(vec) < target_dim:
        vec.append(0.0)
    return np.asarray(vec, dtype=np.float32)


def extract_cone_features(raw_obs: np.ndarray) -> np.ndarray:
    """Convert raw 52-dim `cone_map` obs into 31 normalized, permutation-invariant features.

    All features are derived strictly from ego kinematics + local visible cones (zero
    privileged centerline), separating left (blue), right (yellow), and orange cones
    and estimating local corridor midpoints in three forward distance bins.
    """
    obs = np.asarray(raw_obs, dtype=np.float32).reshape(-1)
    vx = float(obs[0])
    vy = float(obs[1])
    yaw_rate = float(obs[2])
    steer = float(obs[3])

    blues: list[tuple[float, float]] = []
    yellows: list[tuple[float, float]] = []
    oranges: list[tuple[float, float]] = []

    n_cones = (len(obs) - 4) // 3
    for i in range(n_cones):
        lx = float(obs[4 + 3 * i])
        ly = float(obs[4 + 3 * i + 1])
        col_norm = float(obs[4 + 3 * i + 2])
        if lx == 0.0 and ly == 0.0 and col_norm == 0.0:
            continue
        col_id = int(round(col_norm * 4.0))
        # ConeColor enum: BLUE=1, YELLOW=2, ORANGE_SMALL=3, ORANGE_LARGE=4
        if col_id == 1:
            blues.append((lx, ly))
        elif col_id == 2:
            yellows.append((lx, ly))
        else:
            oranges.append((lx, ly))

    blues.sort(key=lambda p: math.hypot(p[0], p[1]))
    yellows.sort(key=lambda p: math.hypot(p[0], p[1]))
    oranges.sort(key=lambda p: math.hypot(p[0], p[1]))

    feats: list[float] = [
        max(-2.0, min(2.0, vx / 15.0)),
        max(-2.0, min(2.0, vy / 5.0)),
        max(-2.0, min(2.0, yaw_rate / 2.0)),
        max(-2.0, min(2.0, steer / 0.45)),
    ]

    # Nearest 4 blue cones (left boundary)
    for k in range(4):
        if k < len(blues):
            feats.extend([blues[k][0] / 25.0, max(-2.0, min(2.0, blues[k][1] / 10.0))])
        else:
            feats.extend([1.0, 0.25])

    # Nearest 4 yellow cones (right boundary)
    for k in range(4):
        if k < len(yellows):
            feats.extend([yellows[k][0] / 25.0, max(-2.0, min(2.0, yellows[k][1] / 10.0))])
        else:
            feats.extend([1.0, -0.25])

    # Nearest 2 orange cones (start/finish or acceleration finish gates)
    for k in range(2):
        if k < len(oranges):
            feats.extend([oranges[k][0] / 25.0, max(-2.0, min(2.0, oranges[k][1] / 10.0))])
        else:
            feats.extend([1.0, 0.0])

    # Estimate corridor midpoint in 3 lookahead bins purely from visible blue/yellow/orange cones
    half_w_default = 1.75
    bin_mids: list[tuple[float, float]] = []
    for lo, hi in ((1.5, 6.5), (6.0, 12.0), (11.5, 20.0)):
        b_bin = [p for p in blues if lo <= p[0] <= hi]
        y_bin = [p for p in yellows if lo <= p[0] <= hi]
        # Treat positive-y orange cones as left, negative-y as right when no blue/yellow in bin
        if not b_bin:
            b_bin = [p for p in oranges if lo <= p[0] <= hi and p[1] > 0.0]
        if not y_bin:
            y_bin = [p for p in oranges if lo <= p[0] <= hi and p[1] < 0.0]

        xc = 0.5 * (lo + hi)
        if b_bin and y_bin:
            bx = sum(p[0] for p in b_bin) / len(b_bin)
            by = sum(p[1] for p in b_bin) / len(b_bin)
            yx = sum(p[0] for p in y_bin) / len(y_bin)
            yy = sum(p[1] for p in y_bin) / len(y_bin)
            mx, my = 0.5 * (bx + yx), 0.5 * (by + yy)
        elif b_bin:
            bx = sum(p[0] for p in b_bin) / len(b_bin)
            by = sum(p[1] for p in b_bin) / len(b_bin)
            mx, my = bx, by - half_w_default
        elif y_bin:
            yx = sum(p[0] for p in y_bin) / len(y_bin)
            yy = sum(p[1] for p in y_bin) / len(y_bin)
            mx, my = yx, yy + half_w_default
        else:
            mx, my = xc, 0.0
        bin_mids.append((mx, my))
        feats.append(max(-2.0, min(2.0, my / 4.0)))
        feats.append(math.atan2(my, max(1.0, mx)))

    # Approximate upcoming path curvature from the 3 midpoint bins
    (x0, y0), (x1, y1), (x2, y2) = bin_mids
    a1 = math.atan2(y1 - y0, max(0.5, x1 - x0))
    a2 = math.atan2(y2 - y1, max(0.5, x2 - x1))
    curv = max(-2.0, min(2.0, (a2 - a1) / 0.6))
    feats.append(curv)

    return np.asarray(feats, dtype=np.float32)


def _make_wrapped_env(
    discipline: str = "trackdrive",
    track: str = "random",
    dynamics: str = "single-track-mf",
    seed: int = 7,
    max_steps: int = 1200,
) -> Any:
    import gymnasium as gym
    from gymnasium import spaces

    class ConeFeatureWrapper(gym.Wrapper):
        def __init__(self, env: gym.Env) -> None:
            super().__init__(env)
            self.observation_space = spaces.Box(
                low=-2.5, high=2.5, shape=(FEATURE_DIM,), dtype=np.float32
            )
            self._prev_steer = 0.0

        def reset(self, **kwargs: Any) -> tuple[np.ndarray, dict[str, Any]]:
            obs, info = self.env.reset(**kwargs)
            self._prev_steer = 0.0
            return extract_cone_features(obs), info

        def step(self, action: Any) -> tuple[np.ndarray, float, bool, bool, dict[str, Any]]:
            obs, reward, term, trunc, info = self.env.step(action)
            feat = extract_cone_features(obs)
            # Pure cone-derived centering & steering smoothness shaping (zero privileged centerline)
            y_mid_near = abs(float(feat[24]))
            y_mid_mid = abs(float(feat[26]))
            steer = float(action[0])
            shaped_r = float(reward) - 0.35 * y_mid_near - 0.15 * y_mid_mid - 0.08 * abs(steer - self._prev_steer)
            self._prev_steer = steer
            return feat, shaped_r, term, trunc, info

    register_gym_envs()
    base = FsdwGymEnv(
        discipline=discipline,
        obs="cone_map",
        track=track,
        dynamics=dynamics,
        seed=seed,
        max_steps=max_steps,
    )
    return ConeFeatureWrapper(base)


# ---------------------------------------------------------------------------
# Expert demonstration collection (for optional BC warm-start before PPO)
# ---------------------------------------------------------------------------


def collect_expert_demos(
    *,
    num_tracks: int = 5,
    steps_per_track: int = 700,
    seed: int = 7,
    dynamics: str = "single-track-mf",
    target_speed: float = 12.5,
    max_lat_accel: float = 6.8,
) -> tuple[np.ndarray, np.ndarray]:
    """Roll out C++20 AutoFollow to collect (feature_obs, action) demos for BC warm-start."""
    core = _import_core()
    profile_p = REPO_ROOT / "spec/examples/vehicle_profile.yaml"
    rules_p = REPO_ROOT / "spec/examples/rules_fsg_2026.yaml"
    vp, sc, profile_raw = load_vehicle_profile(core, profile_p)

    # Mix canonical tracks (trackdrive, acceleration, skidpad) + procedural FSG tracks
    scenarios: list[tuple[Any, str, float]] = []
    for fname, disc, spd in (
        ("spec/examples/track_trackdrive.yaml", "trackdrive", target_speed),
        ("spec/examples/track_acceleration.yaml", "acceleration", 15.0),
        ("spec/examples/track_skidpad.yaml", "skidpad", 9.5),
    ):
        t, _ = load_track(core, REPO_ROOT / fname)
        scenarios.append((t, disc, spd))
    for k in range(max(0, num_tracks - len(scenarios))):
        raw = generate_track(seed=seed + 100 + k, discipline="trackdrive")
        scenarios.append((track_dict_to_core(core, raw), "trackdrive", target_speed))

    obs_list: list[np.ndarray] = []
    act_list: list[np.ndarray] = []

    for idx, (track, disc, spd) in enumerate(scenarios):
        rules, _ = load_rules(core, rules_p, disc)
        af = core.AutoFollowConfig()
        af.target_speed_m_s = spd
        af.max_lateral_accel_m_s2 = max_lat_accel

        oc = core.OrchestratorConfig()
        oc.dynamics_backend = dynamics
        oc.clock_mode = core.ClockMode.STEP_SYNCED
        oc.drive_mode = core.DriveMode.AUTO_FOLLOW
        oc.seed = seed + idx
        oc.start_immediately = True
        oc.lidar.enabled = False
        oc.steering_delay_ms = float(profile_raw["actuation"]["steering_delay_ms"])
        oc.brake_delay_ms = float(profile_raw["actuation"]["brake_delay_ms"])
        oc.drive_delay_ms = float(profile_raw["actuation"].get("drive_delay_ms", 15.0))

        orch = core.Orchestrator(track, rules, vp, sc, af, oc)
        orch.reset(seed + idx)
        prev_out = orch.step()
        rng = np.random.default_rng(seed + idx * 31)
        for step_i in range(steps_per_track):
            if orch.is_done():
                break
            feat = extract_cone_features(encode_cone_map_raw(orch, prev_out))
            # Periodically apply a brief recovery perturbation (DAgger-style) so the policy
            # learns how to steer back to corridor center whenever it drifts off-center.
            if disc in ("trackdrive", "acceleration") and 40 < step_i and (step_i % 65) in (0, 1, 2):
                orch.set_drive_mode(core.DriveMode.AUTONOMOUS)
                perturb = core.ControlCommand()
                perturb.stamp = orch.sim_time()
                perturb.longitudinal_mode = core.LongitudinalMode.ACCELERATION
                perturb.steering_angle = float(rng.choice([-0.14, 0.14]))
                perturb.acceleration = 2.0
                nxt = orch.step(perturb)
                orch.set_drive_mode(core.DriveMode.AUTO_FOLLOW)
                prev_out = nxt
                continue

            nxt = orch.step()
            # Skip post-finish braking samples so policy learns driving (stop handled by mission mgr)
            if any(ev.type.name == "FINISH" for ev in nxt.new_events):
                break
            act = np.array(
                [float(nxt.applied_command.steering_angle), float(nxt.applied_command.acceleration)],
                dtype=np.float32,
            )
            obs_list.append(feat)
            act_list.append(act)
            prev_out = nxt

    return np.stack(obs_list, axis=0), np.stack(act_list, axis=0)


# ---------------------------------------------------------------------------
# Portable pure-NumPy MLP policy export & inference (zero PyTorch overhead)
# ---------------------------------------------------------------------------


def export_sb3_policy_to_npz(model: Any, npz_path: Path, metadata: dict[str, Any]) -> Path:
    """Extract MLP actor weights from a Stable-Baselines3 PPO model into a portable `.npz`."""
    import torch  # type: ignore[import-not-found]

    policy = model.policy
    weights: dict[str, np.ndarray] = {}
    layer_idx = 0
    with torch.no_grad():
        for mod in policy.mlp_extractor.policy_net:
            if isinstance(mod, torch.nn.Linear):
                weights[f"W{layer_idx}"] = mod.weight.detach().cpu().numpy().astype(np.float32)
                weights[f"b{layer_idx}"] = mod.bias.detach().cpu().numpy().astype(np.float32)
                layer_idx += 1
        weights["W_out"] = policy.action_net.weight.detach().cpu().numpy().astype(np.float32)
        weights["b_out"] = policy.action_net.bias.detach().cpu().numpy().astype(np.float32)
        weights["num_hidden"] = np.array([layer_idx], dtype=np.int32)
        weights["act_low"] = np.asarray(model.action_space.low, dtype=np.float32)
        weights["act_high"] = np.asarray(model.action_space.high, dtype=np.float32)

    npz_path.parent.mkdir(parents=True, exist_ok=True)
    np.savez(npz_path, **weights)
    meta_path = npz_path.with_suffix(".json")
    meta_path.write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
    return npz_path


class NumpyMlpPolicy:
    """Fast zero-PyTorch MLP policy loaded from `.npz` exported by `export_sb3_policy_to_npz`."""

    def __init__(self, npz_path: Path) -> None:
        data = np.load(npz_path)
        self.num_hidden = int(data["num_hidden"][0])
        self.layers = [(data[f"W{i}"], data[f"b{i}"]) for i in range(self.num_hidden)]
        self.w_out = data["W_out"]
        self.b_out = data["b_out"]
        self.act_low = data["act_low"]
        self.act_high = data["act_high"]

    def predict(self, obs: np.ndarray) -> np.ndarray:
        h = np.asarray(obs, dtype=np.float32).reshape(-1)
        for w, b in self.layers:
            h = np.tanh(w @ h + b)
        out = self.w_out @ h + self.b_out
        return np.clip(out, self.act_low, self.act_high)


def load_policy(model_path: Path) -> Callable[[np.ndarray], np.ndarray]:
    """Load either a portable `.npz` policy or an SB3 `.zip` checkpoint."""
    p = Path(model_path)
    if p.suffix == ".npz":
        pol = NumpyMlpPolicy(p)
        return pol.predict
    # Prefer sibling `.npz` if present for ultra-fast inference
    sibling_npz = p.with_suffix(".npz")
    if sibling_npz.exists():
        pol = NumpyMlpPolicy(sibling_npz)
        return pol.predict
    from stable_baselines3 import PPO  # type: ignore[import-not-found]

    sb3_model = PPO.load(str(p), device="cpu")
    return lambda obs: np.asarray(sb3_model.predict(obs, deterministic=True)[0], dtype=np.float32)


def make_policy_controller(
    model_path: Path,
    *,
    max_speed_m_s: float = 14.5,
) -> Callable[[Any, Any], tuple[float, float]]:
    """Build a controller callback compatible with `run_simulation` & `run_benchmark_suite`."""
    predict_fn = load_policy(model_path)
    state = {"finished": False}

    def _controller(orch: Any, last_step: Any) -> tuple[float, float]:
        if last_step is None:
            state["finished"] = False
            return 0.0, 4.0

        # Detect FINISH crossing event so the stack performs an FSG-compliant clean stop
        # (Note: current_lap becomes 1 at the START line, so only trigger on FINISH event!)
        for ev in last_step.new_events:
            if ev.type.name == "FINISH":
                state["finished"] = True
        if state["finished"]:
            vx = float(last_step.ground_truth.vx)
            return 0.0, (-12.0 if vx > 0.15 else 0.0)

        raw_obs = encode_cone_map_raw(orch, last_step)
        feat = extract_cone_features(raw_obs)
        act = predict_fn(feat)
        steer = float(np.clip(act[0], -0.45, 0.45))
        accel = float(np.clip(act[1], -12.0, 10.0))
        if float(last_step.ground_truth.vx) > max_speed_m_s and accel > 0.0:
            accel = 0.0
        return steer, accel

    return _controller


# ---------------------------------------------------------------------------
# PPO training, evaluation, and full benchmark suite
# ---------------------------------------------------------------------------


def train_ppo_policy(
    out_path: Path,
    *,
    timesteps: int = 20_000,
    bc_epochs: int = 40,
    seed: int = 7,
    n_envs: int = 4,
    dynamics: str = "single-track-mf",
    track: str = "random",
    learning_rate: float = 1e-4,
) -> dict[str, Any]:
    """Train a Stable-Baselines3 PPO policy on `fsdw/Trackdrive-v0` (with optional BC warm-start)."""
    import torch  # type: ignore[import-not-found]
    from stable_baselines3 import PPO  # type: ignore[import-not-found]
    from stable_baselines3.common.vec_env import DummyVecEnv  # type: ignore[import-not-found]

    torch.manual_seed(seed)
    np.random.seed(seed)

    def _make_env_i(idx: int) -> Callable[[], Any]:
        def _init() -> Any:
            t_spec = "default" if (track == "random" and idx == 0) else track
            return _make_wrapped_env(
                discipline="trackdrive",
                track=t_spec,
                dynamics=dynamics,
                seed=seed + idx * 17,
                max_steps=1200,
            )

        return _init

    vec_env = DummyVecEnv([_make_env_i(i) for i in range(max(1, n_envs))])
    n_steps = max(64, min(512, timesteps // max(1, n_envs * 2)))
    batch_size = min(128, n_steps * max(1, n_envs))

    model = PPO(
        "MlpPolicy",
        vec_env,
        learning_rate=learning_rate,
        n_steps=n_steps,
        batch_size=batch_size,
        n_epochs=6,
        gamma=0.99,
        gae_lambda=0.95,
        clip_range=0.10,
        ent_coef=0.0005,
        policy_kwargs={"net_arch": [64, 64]},
        seed=seed,
        device="cpu",
        verbose=0,
    )

    bc_final_loss: float | None = None
    if bc_epochs > 0:
        demo_obs, demo_act = collect_expert_demos(
            num_tracks=5,
            steps_per_track=600,
            seed=seed,
            dynamics=dynamics,
        )
        obs_t = torch.tensor(demo_obs, dtype=torch.float32)
        act_t = torch.tensor(demo_act, dtype=torch.float32)
        # Weight steering error strongly (rad vs m/s^2 scale)
        loss_w = torch.tensor([25.0, 1.0], dtype=torch.float32)
        opt = torch.optim.Adam(model.policy.parameters(), lr=3e-3)
        batch_sz = 256
        n_samples = obs_t.shape[0]
        for _ in range(bc_epochs):
            perm = torch.randperm(n_samples)
            epoch_loss = 0.0
            n_batches = 0
            for start in range(0, n_samples, batch_sz):
                idx = perm[start : start + batch_sz]
                feats = model.policy.extract_features(obs_t[idx])
                latent_pi, _ = model.policy.mlp_extractor(feats)
                pred = model.policy.action_net(latent_pi)
                loss = ((pred - act_t[idx]) ** 2 * loss_w).mean()
                opt.zero_grad()
                loss.backward()
                opt.step()
                epoch_loss += float(loss.item())
                n_batches += 1
            bc_final_loss = epoch_loss / max(1, n_batches)

        # Tighten initial exploration std so PPO refines cleanly around the warm-started policy
        with torch.no_grad():
            model.policy.log_std.copy_(torch.tensor([-3.0, -1.6], dtype=torch.float32))

    # Genuine RL fine-tuning with PPO on FsdwGymEnv rewards
    if timesteps > 0:
        model.learn(total_timesteps=int(timesteps))

    out_zip = Path(out_path).resolve()
    if out_zip.suffix != ".zip":
        out_zip = out_zip.with_suffix(".zip")
    out_zip.parent.mkdir(parents=True, exist_ok=True)
    model.save(str(out_zip))

    # Evaluate post-training rollout
    eval_res = eval_policy(out_zip, episodes=2, max_steps=800, seed=seed + 50, dynamics=dynamics, track="default")

    meta = {
        "algorithm": "PPO",
        "library": "stable-baselines3",
        "obs_mode": "cone_map_features_31",
        "feature_dim": FEATURE_DIM,
        "timesteps": int(timesteps),
        "bc_epochs": int(bc_epochs),
        "bc_final_loss": round(bc_final_loss, 6) if bc_final_loss is not None else None,
        "dynamics": dynamics,
        "seed": int(seed),
        "git_sha": _git_sha(),
        "eval_mean_reward": eval_res["mean_reward"],
        "eval_mean_progress": eval_res["mean_progress"],
        "created_at": dt.datetime.now(dt.timezone.utc).isoformat().replace("+00:00", "Z"),
    }
    npz_path = export_sb3_policy_to_npz(model, out_zip.with_suffix(".npz"), meta)
    vec_env.close()

    return {
        "model_zip": str(out_zip),
        "model_npz": str(npz_path),
        "metadata_json": str(out_zip.with_suffix(".json")),
        "metadata": meta,
        "eval": eval_res,
    }


def eval_policy(
    model_path: Path,
    *,
    episodes: int = 3,
    max_steps: int = 1000,
    seed: int = 7,
    dynamics: str = "single-track-mf",
    track: str = "default",
    discipline: str = "trackdrive",
) -> dict[str, Any]:
    """Evaluate a trained policy over N episodes on FsdwGymEnv."""
    predict_fn = load_policy(model_path)
    ep_results = []
    for ep in range(episodes):
        env = _make_wrapped_env(
            discipline=discipline,
            track=track,
            dynamics=dynamics,
            seed=seed + ep,
            max_steps=max_steps,
        )
        obs, _ = env.reset(seed=seed + ep)
        total_r = 0.0
        last_info: dict[str, Any] = {}
        for _ in range(max_steps):
            act = predict_fn(obs)
            obs, r, term, trunc, info = env.step(act)
            total_r += float(r)
            last_info = info
            if term or trunc:
                break
        ep_results.append(
            {
                "episode": ep,
                "reward": round(total_r, 3),
                "progress": round(float(last_info.get("progress", 0.0)), 4),
                "laps": int(last_info.get("current_lap", 0)),
                "cones_hit": int(last_info.get("cones_hit", 0)),
                "off_course": int(last_info.get("off_course_count", 0)),
                "status": str(last_info.get("status", "UNKNOWN")),
            }
        )

    return {
        "episodes": ep_results,
        "mean_reward": round(sum(e["reward"] for e in ep_results) / max(1, len(ep_results)), 3),
        "mean_progress": round(sum(e["progress"] for e in ep_results) / max(1, len(ep_results)), 4),
        "total_cones_hit": sum(e["cones_hit"] for e in ep_results),
        "total_off_course": sum(e["off_course"] for e in ep_results),
    }


def bench_policy(
    model_path: Path,
    *,
    output_dir: Path,
    suite_id: str = "bench-rl-ppo",
    stack_name: str = "fsdw-rl-ppo",
    seed: int = 7,
    dynamics_backend: str | None = None,
    record_lidar: bool = False,
) -> dict[str, Any]:
    """Benchmark a trained RL policy across Acceleration, Skidpad, and Trackdrive via `fsdw bench`."""
    controller = make_policy_controller(model_path)
    return run_benchmark_suite(
        rules_path=(REPO_ROOT / "spec/examples/rules_fsg_2026.yaml").resolve(),
        profile_path=(REPO_ROOT / "spec/examples/vehicle_profile.yaml").resolve(),
        output_dir=Path(output_dir).resolve(),
        seed=seed,
        dynamics_backend=dynamics_backend,
        suite_id=suite_id,
        record_lidar=record_lidar,
        stack_name=stack_name,
        controller=controller,
    )


# ---------------------------------------------------------------------------
# CLI subcommands
# ---------------------------------------------------------------------------


def _cmd_rl_train(args: argparse.Namespace) -> int:
    res = train_ppo_policy(
        out_path=args.out,
        timesteps=args.timesteps,
        bc_epochs=args.bc_epochs,
        seed=args.seed,
        n_envs=args.n_envs,
        dynamics=args.dynamics,
        track=args.track,
        learning_rate=args.lr,
    )
    print(json.dumps(res, indent=2))
    return 0


def _cmd_rl_eval(args: argparse.Namespace) -> int:
    res = eval_policy(
        model_path=args.model,
        episodes=args.episodes,
        max_steps=args.max_steps,
        seed=args.seed,
        dynamics=args.dynamics,
        track=args.track,
        discipline=args.discipline,
    )
    print(json.dumps(res, indent=2))
    return 0


def _cmd_rl_run(args: argparse.Namespace) -> int:
    res = run_simulation(
        track_path=args.track.resolve(),
        rules_path=args.rules.resolve(),
        profile_path=args.profile.resolve(),
        output_dir=args.out.resolve(),
        seed=args.seed,
        max_sim_time_s=args.max_time,
        run_id=args.run_id,
        dynamics_backend=args.dynamics,
        record_lidar=args.record_lidar,
        stack_name=args.stack_name,
        controller=make_policy_controller(args.model.resolve(), max_speed_m_s=args.max_speed),
    )
    s = res["summary"]
    m_pc = res["metrics"]["planning_control"]
    cl = m_pc.get("centerline_rmse_m")
    cl_s = f"{cl:.3f} m" if cl is not None else "n/a"
    print(
        f"RL Run {res['metadata_obj']['run_id']} on {res['metadata_obj']['scenario']['track']}: "
        f"{s['status']} | laps={s['current_lap']}/{s['total_laps']} | time={s['corrected_time']:.2f}s | "
        f"DOO={s['cones_hit']} | OC={s['off_course_count']} | CL_RMSE={cl_s} | score={s['score']:.2f}"
    )
    return 0


def _cmd_rl_bench(args: argparse.Namespace) -> int:
    report = bench_policy(
        model_path=args.model,
        output_dir=args.out,
        suite_id=args.suite_id,
        stack_name=args.stack_name,
        seed=args.seed,
        dynamics_backend=args.dynamics,
        record_lidar=args.record_lidar,
    )
    print(
        f"RL Benchmark Suite: {report['suite_id']} ({report['stack']['name']}@{report['stack']['git_sha']}, "
        f"{report['dynamics_backend']}, seed={report['seed']})"
    )
    for d in report["disciplines"]:
        s = d["summary"]
        cl = d["metrics"]["planning_control"]["centerline_rmse_m"]
        cl_s = f"{cl:.3f}m" if cl is not None else "n/a"
        print(
            f"  {d['discipline']:<13} {s['status']:<9} {s['corrected_time']:7.3f} s  "
            f"DOO={s['cones_hit']:<2} OC={s['off_course_count']:<2} CL_RMSE={cl_s:<7} Score={s['score']:6.2f}"
        )
    print(f"Total Score:     {report['total_score']:.2f} pts")
    print(f"Report:          {report['report_html']}")
    return 0


def register_cli(subparsers: argparse._SubParsersAction) -> None:  # type: ignore[type-arg]
    p_rl = subparsers.add_parser("rl", help="Phase 4 RL policy training, evaluation, and stack benchmarking")
    sub = p_rl.add_subparsers(dest="rl_cmd", required=True)

    p_tr = sub.add_parser("train", help="Train a PPO policy on FsdwGymEnv and export .zip + .npz")
    p_tr.add_argument("--out", type=Path, default=REPO_ROOT / "runs/models/ppo_trackdrive.zip")
    p_tr.add_argument("--timesteps", type=int, default=20000)
    p_tr.add_argument("--bc-epochs", type=int, default=40, help="Behavior-cloning warm-start epochs (0 to disable)")
    p_tr.add_argument("--n-envs", type=int, default=4)
    p_tr.add_argument("--lr", type=float, default=1e-4)
    p_tr.add_argument("--dynamics", type=str, default="single-track-mf")
    p_tr.add_argument("--track", type=str, default="random")
    p_tr.add_argument("--seed", type=int, default=7)
    p_tr.set_defaults(func=_cmd_rl_train)

    p_ev = sub.add_parser("eval", help="Evaluate a trained RL policy on FsdwGymEnv")
    p_ev.add_argument("--model", type=Path, required=True)
    p_ev.add_argument("--episodes", type=int, default=3)
    p_ev.add_argument("--max-steps", type=int, default=1000)
    p_ev.add_argument("--discipline", type=str, default="trackdrive")
    p_ev.add_argument("--track", type=str, default="default")
    p_ev.add_argument("--dynamics", type=str, default="single-track-mf")
    p_ev.add_argument("--seed", type=int, default=7)
    p_ev.set_defaults(func=_cmd_rl_eval)

    p_run = sub.add_parser("run", help="Run a trained RL policy on a single track YAML")
    p_run.add_argument("--model", type=Path, required=True)
    p_run.add_argument("--track", type=Path, required=True)
    p_run.add_argument("--rules", type=Path, default=REPO_ROOT / "spec/examples/rules_fsg_2026.yaml")
    p_run.add_argument("--profile", type=Path, default=REPO_ROOT / "spec/examples/vehicle_profile.yaml")
    p_run.add_argument("--out", type=Path, default=REPO_ROOT / "runs")
    p_run.add_argument("--run-id", type=str, default=None)
    p_run.add_argument("--stack-name", type=str, default="fsdw-rl-ppo")
    p_run.add_argument("--dynamics", type=str, default=None)
    p_run.add_argument("--max-speed", type=float, default=14.5)
    p_run.add_argument("--max-time", type=float, default=260.0)
    p_run.add_argument("--seed", type=int, default=7)
    p_run.add_argument("--record-lidar", action="store_true")
    p_run.set_defaults(func=_cmd_rl_run)

    p_bn = sub.add_parser("bench", help="Benchmark a trained RL policy across all FSG disciplines")
    p_bn.add_argument("--model", type=Path, required=True)
    p_bn.add_argument("--out", type=Path, default=REPO_ROOT / "runs")
    p_bn.add_argument("--suite-id", type=str, default="bench-rl-ppo")
    p_bn.add_argument("--stack-name", type=str, default="fsdw-rl-ppo")
    p_bn.add_argument("--dynamics", type=str, default=None)
    p_bn.add_argument("--seed", type=int, default=7)
    p_bn.add_argument("--record-lidar", action="store_true")
    p_bn.set_defaults(func=_cmd_rl_bench)
