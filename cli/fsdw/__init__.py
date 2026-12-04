"""FSD Workbench CLI, evaluation metrics, benchmark runner, and Gymnasium environments."""

__version__ = "0.1.0"

try:
    from fsdw.gym_env import FsdwGymEnv, FsdwVecEnv, register_gym_envs

    register_gym_envs()
except Exception:
    # Keep lightweight imports working before _fsdw_core is compiled.
    pass
