# ADR-0001: Two-Repository Split (`fsdw` + `fsdw_msgs`) and Dual ROS 2 Distros

- **Status**: Accepted
- **Date**: 2026-12-02
- **Related**: [docs/system-design.md](../system-design.md), [spec/topics.md](../../spec/topics.md), [ros/fsdw.repos](../../ros/fsdw.repos)

## Context

Formula Student Driverless teams maintain their own autonomy stacks in separate repositories and container images. Many teams run ROS 2 Jazzy on Ubuntu 24.04 desktops and newer Jetson setups, while a large fraction still run ROS 2 Humble on JetPack 6 / Jetson Orin or Xavier hardware.

If message definitions lived directly inside the monolithic workbench repository, every team stack would have to clone simulator C++ code, Python tooling, Dockerfiles, and platform services just to compile against `/fsdw/*` message types. At the same time, ROS 2 Jazzy and Humble are not DDS wire-compatible across all message layouts.

## Decision

1. **Two-repository split**:
   - Publish `fsdw_msgs` as a lightweight, standalone ROS 2 interface repository (`melihakay/fsdw_msgs`), imported into the `fsdw` workspace via `vcs` ([ros/fsdw.repos](../../ros/fsdw.repos)).
   - Keep the simulator core, CLI, evaluation metrics, platform services, and reference stack inside `fsdw`.
2. **Dual ROS 2 distribution support without cross-distro bridging**:
   - Build and CI-test `fsdw_msgs` and simulator images for **both ROS 2 Jazzy (reference) and ROS 2 Humble**.
   - Enforce **one ROS 2 distro end to end per run** — simulator and team stack never mix distros within the same execution, avoiding bridge maintenance and serialization drift.
3. **Single canonical `/fsdw/*` topic contract**:
   - Both simulation and real-car recordings use the exact same `/fsdw/*` namespace (real cars remap their existing topics in launch files).

## Alternatives Considered

- **Monorepo containing `fsdw_msgs`**: Simpler initially, but forces team stacks to depend on the entire workbench repo or copy-paste `.msg` files.
- **Jazzy-only**: Excludes active FS teams running JetPack 6 / Humble on vehicle compute.
- **Runtime ROS 2 Humble↔Jazzy bridge**: Adds latency, fragility, and subtle QoS/type-hash incompatibilities during closed-loop runs.

## Consequences

- **Positive**: Team stacks take a minimal dependency on `fsdw_msgs` only; `melihakay/fsdw_msgs` is verified independently on both Jazzy and Humble in GitHub Actions; simulation and car logs align topic for topic.
- **Negative**: Interface changes require coordinated tagging/updating between `fsdw_msgs` and `fsdw` (`ros/fsdw.repos`), and CI builds two ROS 2 distro variants for ROS-facing packages.
