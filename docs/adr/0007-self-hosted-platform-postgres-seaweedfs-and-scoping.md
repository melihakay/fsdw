# ADR-0007: Self-Hosted Platform Stack and Phase Scoping / Deferrals

- **Status**: Accepted
- **Date**: 2026-12-03
- **Related**: [deploy/compose.yaml](../../deploy/compose.yaml), [docs/status-and-roadmap.md](../status-and-roadmap.md), [docs/system-design.md](../system-design.md)

## Context

FS Workbench must work with zero background services for solo developers and CI (local filesystem runs + static HTML reports + local Web UI), while also scaling to a self-hosted team platform with persistent run metadata, S3 artifact storage, background benchmark workers, and sim-vs-real dashboards.

Additionally, the primary development workstation has 15–16 GB RAM and ~123 GB free disk, which makes running CARLA UE5 (~130 GB + >16 GB RAM) or Jetson hardware-in-the-loop impractical right now.

## Decision

1. **Dual-backend storage abstraction (`FilesystemStore` and `PlatformStore`)**:
   - Keep `FilesystemStore` as the default zero-dependency local mode reading `./runs`.
   - Implement `PlatformStore` backed by **Postgres 16** (run metadata, stack versions, benchmarks, sim-vs-real reports, `FOR UPDATE SKIP LOCKED` job queue) and **SeaweedFS S3** (content-addressed MCAP/report artifacts), orchestrated via a resource-capped [deploy/compose.yaml](../../deploy/compose.yaml) (`db: 512m`, `objectstore: 512m`, `web: 2g`, `worker: 2g`).
2. **Container resource & host hygiene**:
   - Run all containers as non-root (`1000:1000`, `HOME=/tmp`), with SELinux `:z` bind mounts on Fedora and explicit `--memory` limits.
3. **Explicit current scoping and deferrals**:
   - **Active priority**: Richer Rerun 3D + live streaming, procedural FSG track generator, Sim-vs-Real comparison pipeline, Phase 3 self-hosted platform + upgraded Web UI views, and Phase 4 RL PPO policy training + benchmark parity.
   - **Explicitly deferred**:
     - Synthetic 3D LiDAR dataset exporter (delayed per project priority).
     - CARLA UE5 camera renderer and 3D Blender/UE5 assets (deferred until RAM/disk upgrade).
     - Phase 5 Jetson/CAN real-time hardware-in-the-loop (deferred until vehicle compute hardware is connected; CPU-side CAN/ECU emulator & DBC codec are already built).
     - Phase 6 Community public benchmark instance (starts only after external team adoption).

## Alternatives Considered

- **Requiring Postgres + MinIO/SeaweedFS for all local usage**: Adds heavy friction for quick local dev and CI.
- **MinIO instead of SeaweedFS**: SeaweedFS (`chrislusf/seaweedfs`) is lighter on RAM, single-binary S3-compatible, and Apache-2.0 licensed.
- **Celery + Redis/RabbitMQ for job queueing**: Unnecessary extra containers when Postgres `FOR UPDATE SKIP LOCKED` handles team-scale simulation and benchmark job queues cleanly.

## Consequences

- **Positive**: Fast, zero-service local workflow preserved; self-hosted team stack fits comfortably within ~5 GB total RAM; clear project focus on highest-value headless simulation, sim-vs-real, platform, and RL deliverables.
- **Negative**: Camera-only perception testing and real Jetson timing benchmarks wait until the deferred hardware/renderer phases are resumed.
