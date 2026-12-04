# ADR-0006: In-Process Gymnasium RL Environment Without ROS 2 Overhead

- **Status**: Accepted
- **Date**: 2026-12-03
- **Related**: [cli/fsdw/gym_env.py](../../cli/fsdw/gym_env.py), [core/src/bindings.cpp](../../core/src/bindings.cpp), [docker/Dockerfile.jazzy-dev](../../docker/Dockerfile.jazzy-dev)

## Context

Training reinforcement learning policies over ROS 2 topics introduces IPC serialization, DDS discovery overhead, and wall-clock bottlenecks that make sample collection orders of magnitude slower. At the same time, trained RL policies need to be evaluated fairly against classical autonomy stacks using the exact same race control, tracks, and metrics.

## Decision

1. **In-process C++20 Gymnasium environments**:
   - Bind `_fsdw_core` directly to Python via `pybind11` and expose standard Gymnasium environments (`fsdw/Trackdrive-v0`, `fsdw/Skidpad-v0`, `fsdw/Acceleration-v0`) plus a vectorized wrapper (`FsdwVecEnv`) with **zero ROS 2 overhead**.
   - Support procedural track randomization (`track="random"`) to prevent overfitting to a single circuit.
2. **Lightweight CPU-friendly training image**:
   - Install CPU-only PyTorch + `gymnasium` + `stable-baselines3` in `fsdw-jazzy-dev` so MLP PPO policies train rapidly on CPU without bloating the Docker image with multi-GB CUDA toolkits.
3. **Stack-parity benchmarking**:
   - Package trained policies behind the same controller/stack interface used by `fsdw run` and `fsdw bench` (and ROS 2 wrapper), so RL policies produce standard MCAP runs, `metrics.json`, and side-by-side entries in version comparison views alongside classical stacks.

## Alternatives Considered

- **ROS 2-in-the-loop RL**: Too slow for millions of steps and harder to parallelize deterministically.
- **Separate simplified Python physics for RL**: Creates a massive sim-to-sim gap between RL training and FSD Workbench benchmarking.
- **CUDA PyTorch inside base dev image**: Adds several gigabytes of image size unnecessarily for compact MLP policies where C++ env stepping and CPU inference are already fast.

## Consequences

- **Positive**: High-throughput deterministic rollouts using the exact same dynamics and race control as benchmarks; compact dev image; apples-to-apples comparison between classical and learned stacks.
- **Negative**: Training dependencies (`torch`, `stable-baselines3`) are kept optional so GitHub Actions CI does not download PyTorch during core unit tests (RL tests use `pytest.importorskip`).
