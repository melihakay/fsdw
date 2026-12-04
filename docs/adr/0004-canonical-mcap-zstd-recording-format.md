# ADR-0004: Official MCAP with Zstd Compression as Canonical Recording Format

- **Status**: Accepted
- **Date**: 2026-12-03
- **Related**: [cli/fsdw/mcap_writer.py](../../cli/fsdw/mcap_writer.py), [cli/fsdw/mcap_reader.py](../../cli/fsdw/mcap_reader.py), [cli/fsdw/audit.py](../../cli/fsdw/audit.py)

## Context

FSD Workbench's core abstraction is the **run**: simulation runs, compute-in-the-loop runs, and real car test-day recordings must be stored, audited, replayed, scored, and visualized identically.

An early minimal prototype wrote a simplified custom MCAP-like stream, which lacked full MCAP index/summary compliance and compression, causing compatibility gaps with standard robotics tooling (ROS 2 `rosbag2`, Foxglove/Lichtblick, Rerun, `mcap` CLI).

## Decision

1. **Use the official `mcap` library with `zstandard` chunk compression**:
   - Write standard, indexed, zstd-compressed MCAP files via the official Python `mcap` package (`mcap>=1.2`, `zstandard`).
   - Support reading both JSON-encoded headless payloads and CDR-encoded ROS 2 bags (`mcap-ros2-support`).
2. **One canonical archive format across all run types**:
   - Every run directory stores `run.mcap` alongside `run_metadata.json`, `metrics.json`, and `report.html`.
   - Car runs uploaded via `fsdw upload` undergo a pre-ingest audit (`audit.py`) checking required `/fsdw/*` topics, timestamps, and metadata before registration.
3. **Configurable recording profiles**:
   - Default lightweight profile for fast CI/benchmarks (ground truth, telemetry, controls, race events).
   - Rich debug profile (`--record-lidar` / `debug_compressed`) additionally recording 3D LiDAR point clouds, detected cones, ground-truth cones, and planned paths.

## Alternatives Considered

- **ROS 2 SQLite3 (`.db3`) bags**: Multi-file layout, poorer streaming/random-access performance, being superseded by MCAP as the ROS 2 default.
- **Rerun `.rrd` as the sole recording format**: Rerun `.rrd` is optimized for visualization rather than ROS 2 bag playback, `ros2 bag play`, or external team tooling like Lichtblick/Foxglove.
- **Uncompressed custom binary/JSONL logs**: Much larger on disk and incompatible with standard robotics tools.

## Consequences

- **Positive**: Any standard MCAP tool (`mcap`, `ros2 bag`, Lichtblick, Foxglove, Rerun) can inspect FSD Workbench runs; zstd compression keeps 3D LiDAR runs compact; sim and car runs share one evaluation and replay pipeline.
- **Negative**: Requires `mcap` and `zstandard` dependencies in Python environments (and `mcap-ros2-support` when decoding CDR ROS 2 car bags).
