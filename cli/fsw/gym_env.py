"""Phase 4 Gymnasium environment wrapping C++20 _fsw_core in-process (zero ROS 2 overhead).

Supports:
  - `gym.make("fsw/Trackdrive-v0", obs="cone_map", track="random", seed=7)`
  - `obs`: "state" | "cone_map" | "mock_perception"
  - `track`: "random" (procedural closed-loop FS track from seed) or path to track YAML
  - `dynamics`: "single-track-mf" (default for fast RL) | "open-car-dynamics"
  - Actions in identical SI units as /fsw/control/command: [steering_angle_rad, acceleration_m_s2]
  - Vectorized multi-env runner `FswVecEnv` over multiple in-process C++20 Orchestrators
"""

from __future__ import annotations

import math
import random
from pathlib import Path
from typing import Any

from fsw.runner import REPO_ROOT, _import_core, load_rules, load_track, load_vehicle_profile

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
    """Deterministic procedural closed-loop FS circuit (~230-310 m, 3.5 m width, 4 m cones)."""
    rng = random.Random(seed)
    a = rng.uniform(38.0, 52.0)
    b = rng.uniform(20.0, 30.0)
    c2 = rng.uniform(-7.0, 7.0)
    c3 = rng.uniform(-4.5, 4.5)

    def curve(t: float) -> tuple[float, float]:
        x = a * math.sin(t) + c2 * math.sin(2.0 * t)
        y = b * (1.0 - math.cos(t)) + c3 * (1.0 - math.cos(3.0 * t)) * 0.5
        return x, y

    n_fine = 1000
    pts = [curve(2.0 * math.pi * i / n_fine) for i in range(n_fine)]
    s_cum = [0.0]
    for i in range(1, n_fine + 1):
        p0, p1 = pts[i - 1], pts[i % n_fine]
        s_cum.append(s_cum[-1] + math.hypot(p1[0] - p0[0], p1[1] - p0[1]))
    total_len = s_cum[-1]

    def sample_s(sv: float) -> tuple[float, float]:
        sm = sv % total_len
        lo, hi = 0, n_fine
        while lo + 1 < hi:
            mid = (lo + hi) // 2
            if s_cum[mid] <= sm:
                lo = mid
            else:
                hi = mid
        frac = (sm - s_cum[lo]) / max(1e-9, s_cum[hi] - s_cum[lo])
        p0, p1 = pts[lo], pts[hi % n_fine]
        return p0[0] + frac * (p1[0] - p0[0]), p0[1] + frac * (p1[1] - p0[1])

    def tangent_s(sv: float) -> tuple[float, float]:
        p0, p1 = sample_s(sv - 0.5), sample_s(sv + 0.5)
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        L = max(1e-9, math.hypot(dx, dy))
        return dx / L, dy / L

    x0, y0 = sample_s(0.0)
    tx0, ty0 = tangent_s(0.0)
    yaw0 = math.atan2(ty0, tx0)
    c0, s0 = math.cos(-yaw0), math.sin(-yaw0)

    def world_pt_n(sv: float) -> tuple[float, float, float, float, float, float]:
        px, py = sample_s(sv)
        dx, dy = px - x0, py - y0
        wx, wy = dx * c0 - dy * s0, dx * s0 + dy * c0
        tx, ty = tangent_s(sv)
        wtx, wty = tx * c0 - ty * s0, tx * s0 + ty * c0
        return wx, wy, wtx, wty, -wty, wtx

    t = core.Track()
    t.name = f"procedural-{seed}"
    t.discipline = discipline
    t.closed_loop = True

    n_cl = max(60, int(round(total_len / 1.5)))
    cl = []
    for i in range(n_cl):
        wx, wy, *_ = world_pt_n(total_len * i / n_cl)
        cl.append(core.Vec2(wx, wy))
    t.centerline = cl

    half_w = 1.75
    cones = []
    cid = 0
    for ds in (-0.6, 0.6):
        wx, wy, _, _, nx, ny = world_pt_n(ds)
        for sign in (1.0, -1.0):
            c = core.Cone()
            c.id = cid
            cid += 1
            c.x = wx + sign * half_w * nx
            c.y = wy + sign * half_w * ny
            c.color = core.ConeColor.ORANGE_LARGE
            cones.append(c)

    s_pos = 4.0
    while s_pos < total_len - 3.5:
        wx, wy, _, _, nx, ny = world_pt_n(s_pos)
        for sign, col in ((1.0, core.ConeColor.BLUE), (-1.0, core.ConeColor.YELLOW)):
            c = core.Cone()
            c.id = cid
            cid += 1
            c.x = wx + sign * half_w * nx
            c.y = wy + sign * half_w * ny
            c.color = col
            cones.append(c)
        s_pos += 4.0
    t.cones = cones

    sx, sy, stx, sty, _, _ = world_pt_n(total_len - 6.0)
    sp = core.Pose6Dof()
    sp.x = sx
    sp.y = sy
    sp.yaw = math.atan2(sty, stx)
    t.start_pose = sp

    tl = core.TimingLine()
    tl.name = "start_finish"
    tl.role = "start_finish"
    tl.p1 = core.Vec2(0.0, -2.2)
    tl.p2 = core.Vec2(0.0, 2.2)
    t.timing_lines = [tl]
    return t


class FswGymEnv(_BaseEnv):
    """Gymnasium-compatible Formula Student RL environment over C++20 _fsw_core."""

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


class FswVecEnv:
    """Lightweight synchronous vectorized wrapper over N independent C++20 FswGymEnv instances."""

    def __init__(self, num_envs: int, **env_kwargs: Any) -> None:
        base_seed = int(env_kwargs.pop("seed", 7))
        self.envs = [FswGymEnv(seed=base_seed + i, **env_kwargs) for i in range(num_envs)]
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
        ("fsw/Trackdrive-v0", "trackdrive"),
        ("fsw/Skidpad-v0", "skidpad"),
        ("fsw/Acceleration-v0", "acceleration"),
    ):
        if env_id not in gym.envs.registry:
            gym.register(
                id=env_id,
                entry_point="fsw.gym_env:FswGymEnv",
                kwargs={"discipline": disc},
            )
