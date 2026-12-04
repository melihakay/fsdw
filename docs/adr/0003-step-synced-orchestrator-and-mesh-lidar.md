# ADR-0003: Deterministic Step-Synced Orchestrator and Headless 3D Mesh LiDAR

- **Status**: Accepted
- **Date**: 2026-12-02
- **Related**: [core/include/fsdw_core/orchestrator.hpp](../../core/include/fsdw_core/orchestrator.hpp), [core/include/fsdw_core/lidar.hpp](../../core/include/fsdw_core/lidar.hpp), [core/include/fsdw_core/race_control.hpp](../../core/include/fsdw_core/race_control.hpp)

## Context

Benchmarking autonomy stacks across developer laptops and CI runners fails if results depend on wall-clock scheduling jitter. In addition, CARLA's built-in IMU samples at render frame rate, its GNSS noise is overly simplistic, and rendering LiDAR inside UE5 couples LiDAR perception testing to a 130 GB GPU renderer.

## Decision

1. **Orchestrator-owned clock with three execution modes**:
   - **Step-synced** (default for CI, benchmarks, RL): publishes sensors at sim time `t`, waits for the stack command within `compute_budget` (logging deadline misses and holding last command on timeout), applies modelled compute + actuation delay, advances dynamics in **1 kHz substeps** (`dt = 0.001 s`), and advances the clock.
   - **Paced / real-time** (for interactive debugging and future CIL): paces sim time to wall-clock time.
2. **Dynamics-driven inertial & GNSS sensors**:
   - Generate IMU (specific force + body rates with white noise and bias random walk), wheel speeds, and GNSS/INS directly from the 1 kHz dynamics state and 6-DOF body pose (including pitch/roll and road roughness).
3. **Headless 3D LiDAR ray-caster**:
   - Cast 3D LiDAR beams directly in C++20 (`lidar.cpp`) against the parametric track ground plane and 3D cone frustums (including retro-reflective band intensity signatures and per-point timestamps) using the vehicle's full 6-DOF pose.
4. **Rules-driven Race Control**:
   - Evaluate FSG / FS-AI missions (acceleration, skidpad, autocross, trackdrive), AS state machine, interpolated timing-line crossings, cone hits, and off-course penalties from YAML rules files (`spec/examples/rules_*.yaml`).

## Alternatives Considered

- **Wall-clock ROS 2 timer loop only**: Non-deterministic across machines; flaky CI benchmarks.
- **Game-engine LiDAR + IMU**: Requires GPU rendering even for LiDAR-only teams and produces lower-fidelity IMU timing.

## Consequences

- **Positive**: Identical deterministic results on any machine in step-synced mode; full raw-LiDAR closed-loop reference stack runs in GitHub Actions CI without a GPU; realistic pitch/roll horizon motion in LiDAR scans.
- **Negative**: Stacks running in step-synced mode must respect the step barrier (mitigated by shipping a reference stack implementation and paced fallback mode).
