# ADR-0002: Headless C++20 Core with Pluggable Vehicle Dynamics

- **Status**: Accepted
- **Date**: 2026-12-02
- **Related**: [core/include/fsdw_core/vehicle_model.hpp](../../core/include/fsdw_core/vehicle_model.hpp), [core/src/ocd_vehicle_model.cpp](../../core/src/ocd_vehicle_model.cpp), [core/src/single_track_mf.cpp](../../core/src/single_track_mf.cpp)

## Context

Most existing Formula Student simulators couple physics, sensor simulation, and 3D rendering inside a heavy game engine (UE4/AirSim in FSDS, Gazebo in EUFS). That coupling causes three problems:

1. Game-engine physics are too coarse for tyre slip, load transfer, and Formula Student vehicle dynamics.
2. Requiring a GPU renderer prevents fast CI regression suites, laptops without heavy GPUs, and high-throughput RL training.
3. Teams often want to plug in their own validated vehicle model (e.g., Open-Car-Dynamics, Chrono::Vehicle, or CarMaker) without rewriting race control or sensors.

## Decision

1. **Headless C++20 simulation core (`fsdw_core`)**:
   - Implement the orchestrator, race control, inertial/GNSS/LiDAR sensor models, and vehicle dynamics interface in standalone C++20 with zero ROS 2 or game-engine dependencies, exposed to Python via `pybind11` (`_fsdw_core`).
2. **Pluggable `IVehicleModel` interface**:
   - Define a single step interface (`step(controls, dt) -> state + wheel states`).
   - Ship **TUMFTM Open-Car-Dynamics (OCD)** (`ocd` backend, fetched via `third_party/fetch_ocd.sh`) as the default racing-grade dynamics backend (Magic Formula tyres, drivetrain, steering actuator, aero, sub-10 µs step time).
   - Ship a zero-external-dependency **`single-track-mf`** fallback backend for ultra-fast builds, RL rollouts, and lightweight environments.
   - Leave room for optional high-fidelity backends (e.g., Project Chrono::Vehicle or team adapters).
3. **Optional camera-only rendering**:
   - Keep CARLA 1.0 (UE5) strictly optional and limited to camera frame rendering with physics disabled (car pose teleported from `fsdw_core` 6-DOF state). Race control and ground truth never read from CARLA.

## Alternatives Considered

- **Writing a custom multibody physics engine**: High effort, hard to validate against real FS vehicles; explicitly a non-goal.
- **Using CARLA / Unreal built-in vehicle physics**: Not accurate enough for Formula Student single-seater dynamics and breaks headless execution.
- **Using Gazebo / Ignition for physics and LiDAR**: Harder to guarantee cross-machine step determinism and far slower than in-process C++20 for RL and CI.

## Consequences

- **Positive**: Sub-millisecond headless simulation; runs on a 16 GB RAM CPU-only CI runner or laptop; clean swap between `ocd` and `single-track-mf` via config; deterministic ground truth.
- **Negative**: Requires maintaining C++20 + CMake + pybind11 bindings alongside Python tooling and fetching OCD (`libboost-dev` dependency) when `FSDW_ENABLE_OCD=ON`.
