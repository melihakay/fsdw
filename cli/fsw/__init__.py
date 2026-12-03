"""FS Workbench CLI, evaluation metrics, benchmark runner, and Gymnasium environments."""

__version__ = "0.1.0"

try:
    from fsw.gym_env import FswGymEnv, FswVecEnv, register_gym_envs

    register_gym_envs()
except Exception:
    # Keep lightweight imports working before _fsw_core is compiled.
    pass
