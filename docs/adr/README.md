# Architecture Decision Records (ADRs)

This directory captures the major architectural and engineering decisions made while designing and building **FSD Workbench**. Each ADR records the context, the decision, the alternatives considered, and the trade-offs/consequences.

## Index

| ADR | Title | Status | Date | Summary |
| --- | --- | --- | --- | --- |
| [ADR-0001](0001-two-repo-split-and-dual-ros2-distros.md) | Two-Repository Split (`fsdw` + `fsdw_msgs`) and Dual ROS 2 Distros | Accepted | 2026-12-02 | Keep `fsdw_msgs` standalone so team stacks avoid platform bloat; support Jazzy and Humble without cross-distro bridging inside a run. |
| [ADR-0002](0002-headless-cpp20-core-with-pluggable-dynamics.md) | Headless C++20 Core with Pluggable Vehicle Dynamics | Accepted | 2026-12-02 | Use TUMFTM Open-Car-Dynamics as default (with `single-track-mf` fallback) in a headless C++20 core; keep CARLA UE5 strictly optional for camera rendering only. |
| [ADR-0003](0003-step-synced-orchestrator-and-mesh-lidar.md) | Deterministic Step-Synced Orchestrator and Headless 3D Mesh LiDAR | Accepted | 2026-12-02 | Own the simulation clock with 1 kHz substeps, compute IMU/GNSS from dynamics, and ray-cast 3D LiDAR in C++20 for determinism and speed. |
| [ADR-0004](0004-canonical-mcap-zstd-recording-format.md) | Official MCAP with Zstd Compression as Canonical Recording Format | Accepted | 2026-12-03 | Record simulation, CIL, and real-car runs in official MCAP (zstd chunks) using identical `/fsdw/*` topic names. |
| [ADR-0005](0005-rerun-web-viewer-lazy-rrd-and-live-grpc.md) | Self-Hosted Rerun Web Viewer with Lazy `.rrd` Caching and Live gRPC | Accepted | 2026-12-03 | Replace Lichtblick with self-hosted Rerun WASM (`0.45.0`), keep MCAP canonical, lazily export `/runs/{id}/run.rrd`, and stream live telemetry over gRPC (`:9876`). |
| [ADR-0006](0006-in-process-gymnasium-rl-without-ros2.md) | In-Process Gymnasium RL Environment Without ROS 2 Overhead | Accepted | 2026-12-03 | Expose `_fsdw_core` via pybind11 directly to `FsdwGymEnv`/`FsdwVecEnv` for fast CPU RL training, then package policies for standard stack benchmarking. |
| [ADR-0007](0007-self-hosted-platform-postgres-seaweedfs-and-scoping.md) | Self-Hosted Platform Stack and Phase Scoping / Deferrals | Accepted | 2026-12-03 | Use Postgres 16 + SeaweedFS S3 + Web UI + job worker via `docker compose` (with zero-service `FilesystemStore` fallback), while deferring CARLA UE5, 3D dataset export, and Phase 5 HIL. |
| [ADR-0008](0008-three-repo-split-wheelie-ecu-and-distributed-cil.md) | Three-Repository Split (`fsdw` + `fsdw_msgs` + `wheelie`), Team-Owned ECU Simulation, and Distributed CIL Topology | Accepted | 2026-12-04 | Move team autonomy stack, ECU simulator, and RL agent into private `melihakay/wheelie`; expose `EcuPlantLink` (in-process + TCP) & `ControllerPlugin` in `fsdw`; assign `celebi` (12 GB VRAM) to CARLA/Sim/ECU/RL and `dell-otosan` (125 GB RAM, 6 GB VRAM) to CIL autonomy stack. |

## Adding a New ADR

1. Create `docs/adr/NNNN-short-kebab-title.md` using the next sequential 4-digit number.
2. Include `Status`, `Date`, `Context`, `Decision`, `Alternatives Considered`, and `Consequences`.
3. Add a row to the index table above and link the ADR from related design or architecture docs.
