"""Phase 4 Gymnasium environment wrapping C++20 _fsdw_core in-process (zero ROS 2 overhead).

Supports:
  - `gym.make("fsdw/Trackdrive-v0", obs="cone_map", track="random", seed=7)`
  - `obs`: "state" | "cone_map" | "mock_perception"
  - `track`: "random" (procedural closed-loop FS track from seed) or path to track YAML
  - `dynamics`: "single-track-mf" (default for fast RL) | "open-car-dynamics" | "chrono-vehicle"
  - Actions in identical SI units as /fsdw/control/command: [steering_angle_rad, acceleration_m_s2]
  - Vectorized multi-env runner `FsdwVecEnv` over multiple in-process C++20 Orchestrators
"""

from __future__ import annotations

import math
import random
from pathlib import Path
from typing import Any

from fsdw.runner import REPO_ROOT, _import_core, load_rules, load_track, load_vehicle_profile
from fsdw.trackgen import generate_track, track_dict_to_core

try:
    import numpy as np
except ImportError:  # pragma: no cover
    np = None  # type: ignore[assignment]

try:
    import gymnasium as gym
    from gymnasium import spaces

    _HAS_GYM = True
except ImportError:
    _HAS_GYM = False

    class _FallbackBox:
        def __init__(self, low: list[float], high: list[float], shape: tuple[int, ...]) -> None:
            self.low = low
            self.high = high
            self.shape = shape
            self._rng = random.Random(0)

        def seed(self, s: int) -> None:
            self._rng.seed(s)

        def sample(self) -> list[float]:
            return [self._rng.uniform(lo, hi) for lo, hi in zip(self.low, self.high)]

    class _FallbackEnv:
        metadata: dict[str, Any] = {}

    gym = None  # type: ignore[assignment]
    spaces = None  # type: ignore[assignment]


_BaseEnv = gym.Env if _HAS_GYM else _FallbackEnv  # type: ignore[misc]


def _make_procedural_track(core: Any, seed: int, discipline: str = "trackdrive") -> Any:
    """Deterministic procedural FSG-valid closed-loop circuit via `fsdw.trackgen`."""
    gen_disc = discipline if discipline in ("autocross", "trackdrive", "custom") else "trackdrive"
    raw = generate_track(seed=seed, discipline=gen_disc)
    track = track_dict_to_core(core, raw)
    track.discipline = discipline
    return track


class FsdwGymEnv(_BaseEnv):
    """Gymnasium-compatible Formula Student RL environment over C++20 _fsdw_core."""

    metadata = {"render_modes": []}

    def __init__(
        self,
        discipline: str = "trackdrive",
        obs: str = "cone_map",
        track: str = "default",
        dynamics: str = "single-track-mf",
        seed: int = 7,
        max_steps: int = 2000,
        max_cones: int = 16,
    ) -> None:
        super().__init__()
        if obs not in ("state", "cone_map", "mock_perception"):
            raise ValueError(f"Unsupported obs mode: {obs}")

        self._core = _import_core()
        self._discipline = discipline
        self._obs_mode = obs
        self._track_spec = track
        self._dynamics = dynamics
        self._seed = int(seed)
        self._max_steps = int(max_steps)
        self._max_cones = int(max_cones)

        rules_path = REPO_ROOT / "spec/examples/rules_fsg_2026.yaml"
        profile_path = REPO_ROOT / "spec/examples/vehicle_profile.yaml"
        self._rules, _ = load_rules(self._core, rules_path, discipline)
        self._vp, self._sensor_cfg, self._profile_raw = load_vehicle_profile(self._core, profile_path)

        self._obs_dim = 7 if obs == "state" else (4 + 3 * self._max_cones)
        act_low = [-self._vp.max_steering_angle_rad, -self._vp.max_decel_m_s2]
        act_high = [self._vp.max_steering_angle_rad, self._vp.max_accel_m_s2]

        if _HAS_GYM and np is not None:
            self.action_space = spaces.Box(
                low=np.array(act_low, dtype=np.float32),
                high=np.array(act_high, dtype=np.float32),
                dtype=np.float32,
            )
            self.observation_space = spaces.Box(
                low=-np.inf, high=np.inf, shape=(self._obs_dim,), dtype=np.float32
            )
        else:
            self.action_space = _FallbackBox(act_low, act_high, (2,))
            self.observation_space = _FallbackBox(
                [-1e6] * self._obs_dim, [1e6] * self._obs_dim, (self._obs_dim,)
            )

        self._orch: Any = None
        self._last_progress = 0.0
        self._last_laps = 0
        self._step_i = 0

    def _build_track(self, seed: int) -> Any:
        if self._track_spec == "random":
            return _make_procedural_track(self._core, seed, self._discipline)
        if self._track_spec == "default":
            default_map = {
                "acceleration": REPO_ROOT / "spec/examples/track_acceleration.yaml",
                "skidpad": REPO_ROOT / "spec/examples/track_skidpad.yaml",
                "trackdrive": REPO_ROOT / "spec/examples/track_trackdrive.yaml",
            }
            path = default_map.get(self._discipline, REPO_ROOT / "spec/examples/track_trackdrive.yaml")
        else:
            path = Path(self._track_spec)
        t, _ = load_track(self._core, path)
        return t

    def _encode_obs(self, step_out: Any) -> Any:
        gt = step_out.ground_truth
        if self._obs_mode == "state":
            vec = [
                float(gt.vx),
                float(gt.vy),
                float(gt.yaw_rate),
                float(gt.wheels.steering_angle),
                float(gt.ax),
                float(gt.ay),
                float(step_out.race.progress),
            ]
        else:
            vec = [
                float(gt.vx),
                float(gt.vy),
                float(gt.yaw_rate),
                float(gt.wheels.steering_angle),
            ]
            local_cones: list[tuple[float, float, float, float]] = []
            if self._obs_mode == "mock_perception":
                for c in step_out.mock_cones:
                    r = math.hypot(c.x, c.y)
                    local_cones.append((r, float(c.x), float(c.y), float(int(c.color)) / 4.0))
            else:
                cos_y = math.cos(-gt.pose.yaw)
                sin_y = math.sin(-gt.pose.yaw)
                for c in self._orch.live_cones():
                    if c.knocked_over:
                        continue
                    dx = c.x - gt.pose.x
                    dy = c.y - gt.pose.y
                    lx = dx * cos_y - dy * sin_y
                    ly = dx * sin_y + dy * cos_y
                    if lx < -1.0:
                        continue
                    r = math.hypot(lx, ly)
                    if r <= 25.0:
                        local_cones.append((r, lx, ly, float(int(c.color)) / 4.0))
            local_cones.sort(key=lambda item: item[0])
            for item in local_cones[: self._max_cones]:
                vec.extend([item[1], item[2], item[3]])
            while len(vec) < self._obs_dim:
                vec.append(0.0)

        if np is not None:
            return np.asarray(vec, dtype=np.float32)
        return vec

    def reset(
        self, *, seed: int | None = None, options: dict[str, Any] | None = None
    ) -> tuple[Any, dict[str, Any]]:
        if seed is not None:
            self._seed = int(seed)
        if _HAS_GYM:
            super().reset(seed=self._seed)  # type: ignore[misc]
        elif hasattr(self.action_space, "seed"):
            self.action_space.seed(self._seed)

        track = self._build_track(self._seed)
        af = self._core.AutoFollowConfig()
        oc = self._core.OrchestratorConfig()
        oc.dynamics_backend = self._dynamics
        oc.clock_mode = self._core.ClockMode.STEP_SYNCED
        oc.drive_mode = self._core.DriveMode.AUTONOMOUS
        oc.perception_mode = (
            self._core.PerceptionMode.MOCK_PERCEPTION
            if self._obs_mode == "mock_perception"
            else self._core.PerceptionMode.RAW
        )
        oc.steering_delay_ms = float(self._profile_raw["actuation"]["steering_delay_ms"])
        oc.brake_delay_ms = float(self._profile_raw["actuation"]["brake_delay_ms"])
        oc.drive_delay_ms = float(self._profile_raw["actuation"].get("drive_delay_ms", 15.0))
        oc.seed = self._seed
        oc.start_immediately = True
        oc.lidar.enabled = False  # bypass 3D LiDAR for fast RL throughput

        self._orch = self._core.Orchestrator(track, self._rules, self._vp, self._sensor_cfg, af, oc)
        zero_cmd = self._core.ControlCommand()
        init_out = self._orch.step(zero_cmd)
        self._last_progress = float(init_out.race.progress)
        self._last_laps = int(init_out.race.current_lap)
        self._step_i = 0

        info = {
            "track": track.name,
            "dynamics": self._orch.dynamics_backend_name(),
            "seed": self._seed,
        }
        return self._encode_obs(init_out), info

    def step(self, action: Any) -> tuple[Any, float, bool, bool, dict[str, Any]]:
        cmd = self._core.ControlCommand()
        cmd.stamp = self._orch.sim_time()
        cmd.longitudinal_mode = self._core.LongitudinalMode.ACCELERATION
        cmd.steering_angle = float(action[0])
        cmd.acceleration = float(action[1])

        out = self._orch.step(cmd)
        self._step_i += 1

        # Reward from RaceControl: progress + lap completion - penalties
        prog = float(out.race.progress)
        d_prog = prog - self._last_progress
        if d_prog < -0.5:
            d_prog += 1.0  # wrapped across start/finish line
        elif d_prog > 0.5:
            d_prog -= 1.0
        self._last_progress = prog

        reward = 100.0 * max(-0.05, d_prog) + 0.05 * max(0.0, float(out.ground_truth.vx))
        if int(out.race.current_lap) > self._last_laps and self._last_laps > 0:
            reward += 20.0
        self._last_laps = int(out.race.current_lap)

        for ev in out.new_events:
            if ev.type == self._core.RaceEventType.CONE_HIT:
                reward -= 10.0
            elif ev.type == self._core.RaceEventType.OFF_COURSE:
                reward -= 25.0
            elif ev.type == self._core.RaceEventType.DNF or ev.type == self._core.RaceEventType.EMERGENCY:
                reward -= 50.0
            elif ev.type == self._core.RaceEventType.FINISH:
                reward += 50.0

        terminated = bool(self._orch.is_done())
        truncated = (not terminated) and (self._step_i >= self._max_steps)

        info = {
            "sim_time": float(out.sim_time),
            "status": out.race.status.name,
            "current_lap": int(out.race.current_lap),
            "cones_hit": int(out.race.cones_hit),
            "off_course_count": int(out.race.off_course_count),
            "progress": prog,
            "score": float(out.race.score),
        }
        return self._encode_obs(out), float(reward), terminated, truncated, info


class FsdwVecEnv:
    """Lightweight synchronous vectorized wrapper over N independent C++20 FsdwGymEnv instances."""

    def __init__(self, num_envs: int, **env_kwargs: Any) -> None:
        base_seed = int(env_kwargs.pop("seed", 7))
        self.envs = [FsdwGymEnv(seed=base_seed + i, **env_kwargs) for i in range(num_envs)]
        self.num_envs = num_envs

    def reset(self, seed: int | None = None) -> tuple[list[Any], list[dict[str, Any]]]:
        obs_list, info_list = [], []
        for i, env in enumerate(self.envs):
            o, inf = env.reset(seed=(seed + i) if seed is not None else None)
            obs_list.append(o)
            info_list.append(inf)
        return obs_list, info_list

    def step(self, actions: list[Any]) -> tuple[list[Any], list[float], list[bool], list[bool], list[dict[str, Any]]]:
        obs_l, rew_l, term_l, trunc_l, info_l = [], [], [], [], []
        for env, act in zip(self.envs, actions):
            o, r, te, tr, inf = env.step(act)
            if te or tr:
                o, _ = env.reset()
            obs_l.append(o)
            rew_l.append(r)
            term_l.append(te)
            trunc_l.append(tr)
            info_l.append(inf)
        return obs_l, rew_l, term_l, trunc_l, info_l


def register_gym_envs() -> None:
    if not _HAS_GYM:
        return
    for env_id, disc in (
        ("fsdw/Trackdrive-v0", "trackdrive"),
        ("fsdw/Skidpad-v0", "skidpad"),
        ("fsdw/Acceleration-v0", "acceleration"),
    ):
        if env_id not in gym.envs.registry:
            gym.register(
                id=env_id,
                entry_point="fsdw.gym_env:FsdwGymEnv",
                kwargs={"discipline": disc},
            )
