# ADR-0005: Self-Hosted Rerun Web Viewer with Lazy `.rrd` Caching and Live gRPC

- **Status**: Accepted
- **Date**: 2026-12-03
- **Related**: [cli/fsdw/rerun_viewer.py](../../cli/fsdw/rerun_viewer.py), [cli/fsdw/web.py](../../cli/fsdw/web.py), [cli/fsdw/runner.py](../../cli/fsdw/runner.py)

## Context

The initial web UI embedded Lichtblick's web build for bag inspection. During real testing on iPadOS Safari over LAN WiFi, Lichtblick failed at startup with a Web Worker initialization error (`this.#e.initWorker is not a function`), and its bundling/browser compatibility proved fragile for self-hosted mobile/tablet viewing.

Meanwhile, **Rerun** (`rerun-sdk`, MIT / Apache-2.0) provides a fast WebAssembly 3D + time-series web viewer, custom blueprints, native 3D point clouds and vehicle/cone overlays, and live gRPC streaming.

Two design questions followed:
1. Why convert MCAP to `.rrd` instead of loading `.mcap` directly in Rerun?
   - Rerun's raw MCAP loader ingests generic ROS/JSON blobs without FS-specific 3D semantics (colored FSG cones, vehicle 6-DOF bounding box, Hungarian TP/FP/FN perception match lines, track centreline, custom multi-panel blueprint). Exporting a curated `.rrd` turns any FSD Workbench MCAP into a rich, immediately readable 3D workspace while keeping `run.mcap` as the single source of truth.
2. During iPadOS Safari testing, Rerun rejected `/runs/{id}/rrd` with `Failed to parse URL` because Rerun's HTTP loader inspects the URL path extension (`.rrd`, `.mcap`) to pick a decoder.

## Decision

1. **Adopt self-hosted Rerun WASM (`rerun-sdk 0.45.0`) as the embedded web viewer**:
   - Run `rerun --serve-web --bind 0.0.0.0 --web-viewer-port 9090 --port 9876` alongside `fsdw.web` (`:8080`), with `RERUN_ANALYTICS=0`.
   - Keep `run.mcap` canonical so desktop Lichtblick/Foxglove users remain fully supported.
2. **Click-to-load embedded viewer + lazy `.rrd` generation and caching**:
   - On `/runs/{id}/view`, keep the embedded Rerun `<iframe>` paused behind an explicit **Load Visualization** button (no automatic `src` load on page open) so inspecting KPIs/laps never triggers unwanted WASM loading or `.rrd` conversion.
   - Generate `run.rrd` on first request (re-generating automatically if `run.mcap` is newer) and cache it inside the run directory, avoiding wasted conversion time for CI/batch runs that are never opened in the viewer.
   - Serve the recording at `/runs/{id}/run.rrd` (and `/runs/{id}/run.mcap`) with `Accept-Ranges: bytes`, HTTP `206 Partial Content`, and `Access-Control-Expose-Headers: Content-Length, Content-Range, Accept-Ranges` for cross-origin Safari/iPadOS WASM streaming.
3. **Shared rich 3D logger, dual 3D camera tabs & live gRPC streaming**:
   - Implement a single `RerunRunLogger` + `default_fsdw_blueprint()` in [cli/fsdw/rerun_viewer.py](../../cli/fsdw/rerun_viewer.py) shared by both offline `.rrd` export and live `--live-rerun` gRPC streaming (`rerun+http://<host>:9876/proxy`).
   - Ship two switchable 3D camera tabs in `default_fsdw_blueprint()`: **3D Vehicle (Follow)** (`origin="/world/vehicle"` chase camera) and **3D World (Fixed)** (`origin="/world"` full-track view), supporting both simulation (`/fsdw/ground_truth/odometry`) and real/vehicle (`/fsdw/estimation/odometry`) recordings.
   - Visualize track cones, 6-DOF vehicle chassis + wheels, 3D LiDAR point clouds (intensity-colored for retro-reflective cone stripes vs. ground), detected vs. ground-truth cones (TP/FP/FN + Hungarian match lines), planned path, wheel speeds, velocity/acceleration, steering/yaw, and race events.

## Alternatives Considered

- **Debugging/forking Lichtblick web build**: High maintenance burden on third-party frontend internals and poor Safari/iPadOS Web Worker stability.
- **Loading raw `.mcap` directly in Rerun**: Loses FSG cone colors, 6-DOF car mesh, TP/FP/FN matching overlays, and curated multi-panel blueprints.
- **Eager `.rrd` export after every run**: Wastes CPU and disk space on headless CI/benchmark batches that are only scored numerically.

## Consequences

- **Positive**: Verified working smoothly on desktop browsers and iPadOS Safari over LAN; rich domain-specific 3D LiDAR + perception debugging; zero extra cost on CI runs that don't open the UI; live simulation streaming supported over the same Rerun viewer.
- **Negative**: Adds `rerun-sdk` as an optional dependency (gracefully skipped in lightweight CI environments) and opens two viewer ports (`9090` HTTP WASM + `9876` gRPC proxy) when serving the web UI.
