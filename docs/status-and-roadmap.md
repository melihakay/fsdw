# FS Workbench — Current Status & Next Steps

_Last updated: 2026-12-04_

This document tracks **where FS Workbench is today**, what is shipped and verified, and which workstreams are intentionally deferred.

---

## 1. Roadmap Overview

```mermaid
flowchart LR
    P0["Phase 0: Foundations\n(DONE — CI Green)"]
    P1["Phase 1: Headless Core &\nROS 2 Reference Stack\n(DONE — CI Green)"]
    P1Plus["Richer Rerun 3D, Live gRPC\n& Procedural Trackgen\n(DONE)"]
    P2["Phase 2: Cameras & 3D Datasets\n(DEFERRED — Faults Done)"]
    P3["Phase 3: Car Runs, Sim-vs-Real\n& Self-Hosted Platform\n(DONE)"]
    P4["Phase 4: Gymnasium RL &\nPolicy Benchmarking\n(DONE)"]
    P5["Phase 5: Jetson & Real CAN HIL\n(DEFERRED — CPU ECU Done)"]
    P6["Phase 6: Community Benchmark\n(FUTURE)"]

    P0 --> P1
    P1 --> P1Plus
    P1 --> P2
    P1 --> P3
    P1 --> P4
    P1 --> P5
    P1Plus --> P3
    P1Plus --> P4
    P3 --> P6

    style P0 fill:#d4edda,stroke:#28a745,color:#155724
    style P1 fill:#d4edda,stroke:#28a745,color:#155724
    style P1Plus fill:#d4edda,stroke:#28a745,color:#155724
    style P3 fill:#d4edda,stroke:#28a745,color:#155724
    style P4 fill:#d4edda,stroke:#28a745,color:#155724
    style P2 fill:#e2e3e5,stroke:#6c757d,color:#383d41
    style P5 fill:#e2e3e5,stroke:#6c757d,color:#383d41
    style P6 fill:#f8f9fa,stroke:#adb5bd,color:#495057
```

---

## 2. Where We Are Today

### Shipped on `origin/main` (`a1fdd41`, GitHub Actions CI Green)

| Phase / Area | Implemented & Verified | Key Files |
| --- | --- | --- |
| **Phase 0 · Foundations** | Two-repo split (`melihakay/fsw` + `melihakay/fsw_msgs`), Interface Spec v0.1.0 (JSON Schemas, topic/QoS contract, OpenAPI draft, FSG & FS-AI rules YAMLs, example tracks, offline validator), Jazzy + Humble CI on `fsw_msgs`, `spec-and-core` + `ros2-trackdrive-benchmark` CI on `fsw` | [spec/](../spec/README.md), [ros/fsw.repos](../ros/fsw.repos), [docker/Dockerfile.jazzy-dev](../docker/Dockerfile.jazzy-dev) |
| **Phase 1 · Headless C++20 Core** | Orchestrator (step-synced & paced clocks, actuation delay, deadline logging), TUMFTM Open-Car-Dynamics (`ocd`) + `single-track-mf` backends, FSG 2026/2027 race control (acceleration, skidpad, autocross, trackdrive, AS state machine, cone hits, off-course, timing), 1 kHz IMU/wheel-speed/GNSS models, headless 3D LiDAR ray-caster, auto-follow driver, pybind11 `_fsw_core` | [core/include/fsw_core/](../core/include/fsw_core/orchestrator.hpp), [core/src/](../core/src/orchestrator.cpp), [core/tests/test_core.cpp](../core/tests/test_core.cpp) |
| **Phase 1 · ROS 2 Bridge & Reference Stack** | `fsw_sim_node` ROS 2 bridge + `fsw_reference_stack` (raw-LiDAR cone clustering, EKF, centreline midpoint planner, pure pursuit + PI speed controller); completes Trackdrive closed-loop in CI | [ros/src/fsw_sim_node/](../ros/src/fsw_sim_node/package.xml), [ros/src/fsw_reference_stack/](../ros/src/fsw_reference_stack/package.xml) |
| **Recording, Metrics & CLI** | Official `mcap` + zstd writer/reader, `metrics.py` scoring, static HTML reports, `fsw run`, `fsw bench`, `fsw eval`, `fsw upload` pre-ingest audit | [cli/fsw/mcap_writer.py](../cli/fsw/mcap_writer.py), [cli/fsw/metrics.py](../cli/fsw/metrics.py), [cli/fsw/bench.py](../cli/fsw/bench.py), [cli/fsw/audit.py](../cli/fsw/audit.py) |
| **Visualization & Web UI (v1)** | Local Web UI (`:8080`) + self-hosted Rerun WASM viewer (`:9090`), lazy `.rrd` export served at `/runs/{id}/run.rrd` with HTTP 206 byte-range & CORS headers (verified on desktop & iPadOS Safari over LAN WiFi) | [cli/fsw/web.py](../cli/fsw/web.py), [cli/fsw/rerun_viewer.py](../cli/fsw/rerun_viewer.py) |
| **Faults, Replay, SysID & CPU ECU** | Fault injection, open-loop log replay, SysID fitting helpers, CPU-only CAN/ECU emulator & DBC reference codec | [cli/fsw/faults.py](../cli/fsw/faults.py), [cli/fsw/sysid.py](../cli/fsw/sysid.py), [cli/fsw/ecu.py](../cli/fsw/ecu.py) |
| **Phase 4 · Gymnasium Env (Foundation)** | In-process C++20 `FswGymEnv` & `FswVecEnv` (`fsw/Trackdrive-v0`, `fsw/Skidpad-v0`, `fsw/Acceleration-v0`) with zero ROS 2 overhead | [cli/fsw/gym_env.py](../cli/fsw/gym_env.py) |

### Completed Locally (Uncommitted in Working Tree)

- **Dev Image Upgrade (`fsw-jazzy-dev`)**: Rebuilt with CPU-only PyTorch, `gymnasium>=1.0`, `stable-baselines3>=2.4`, `mcap-ros2-support>=0.5`, `psycopg[binary]>=3.2`, `boto3>=1.34`.
- **Richer Rerun 3D + Live gRPC Streaming (Verified)**:
  - [cli/fsw/rerun_viewer.py](../cli/fsw/rerun_viewer.py): `default_fsw_blueprint()`, shared `RerunRunLogger` for offline `.rrd` export and live gRPC streaming, 3D LiDAR point clouds (colored by retro-reflective cone stripe vs. ground intensity), detected vs. GT cones with Hungarian TP/FP/FN matching & match lines, planned path, wheel speeds, and `--port 9876` gRPC proxy startup.
  - [cli/fsw/runner.py](../cli/fsw/runner.py) & [cli/fsw/bench.py](../cli/fsw/bench.py): `--record-lidar`, `--recording-profile`, `--live-rerun`, `--live-pace`, `stack: {name, git_sha}` metadata, and pluggable `controller` hook.
  - [cli/fsw/cli.py](../cli/fsw/cli.py): Auto-discovered plugin hooks (`trackgen`, `simreal`, `platform.cli`, `rl`) and new CLI flags.
- **Platform Compose Draft**: Initial [deploy/compose.yaml](../deploy/compose.yaml), [deploy/.env.example](../deploy/.env.example), and [deploy/s3_config.json](../deploy/s3_config.json) (Postgres 16 + SeaweedFS S3 + Web UI + worker with memory caps).

---

## 3. Immediate Next Steps (Active Sprint)

Work proceeds sequentially through the four active deliverables:

### Step 1 — Procedural FSG Track Generator (`cli/fsw/trackgen.py`) ✅
- [x] Implement deterministic FSG-valid closed-loop Autocross/Trackdrive generator (`generate_track`, `validate_track`, `track_dict_to_core`, `write_track_yaml`).
- [x] Enforce FSG constraints: width ≥ 3.0 m (default 3.5 m), min turn radius ≥ 4.5 m (default 5.5 m), max straight ≤ 80 m, lap length 200–500 m, no self-intersections (clearance ≥ width + 3.0 m), cone spacing ≤ 5.0 m (denser in turns), blue left / yellow right / orange-large start-finish.
- [x] Expose `fsw track generate` and `fsw track validate` CLI commands.
- [x] Wire `trackgen` into [cli/fsw/gym_env.py](../cli/fsw/gym_env.py) for `track="random"` RL training.
- [x] Add [cli/tests/test_trackgen.py](../cli/tests/test_trackgen.py) (determinism, schema validation across 20 seeds, blue-left geometry check, closed-loop `_fsw_core` `FINISHED` with 0 off-course across multiple seeds).

### Step 2 — Sim-vs-Real Comparison Pipeline (`cli/fsw/simreal.py`) ✅
- [x] Implement `twin_from_layout`, `twin_from_slam_map` (with `circular_flags` warning when mapping/perception is evaluated against its own SLAM map), `compare_runs`, `run_sim_vs_real`, and `make_synthetic_vehicle_run`.
- [x] Compute stack-level metric deltas, trajectory mean/max lateral deviation, speed-profile RMSE, pure-Python KS and 1-Wasserstein distribution shift statistics, and open-loop replay checks into `simreal.json`.
- [x] Expose `fsw simreal compare` and `fsw simreal demo` CLI commands.
- [x] Add [cli/tests/test_simreal.py](../cli/tests/test_simreal.py) and generate a live demo comparison in `runs/simreal-demo`.

### Step 3 — Phase 3 Self-Hosted Platform & Upgraded Web UI Views ✅
- [x] Review and finalize [deploy/compose.yaml](../deploy/compose.yaml), [deploy/.env.example](../deploy/.env.example), and [deploy/s3_config.json](../deploy/s3_config.json).
- [x] Implement `cli/fsw/platform/` (`db.py`, `store.py`, `worker.py`, `cli.py`): `FilesystemStore` (default zero-service) and `PlatformStore` (Postgres 16 + SeaweedFS S3 content-addressed artifacts + `FOR UPDATE SKIP LOCKED` job worker + `fsw platform init|sync|worker|submit`).
- [x] Upgrade [cli/fsw/web.py](../cli/fsw/web.py) and wire `--store` / `--rerun-grpc-port` in [cli/fsw/cli.py](../cli/fsw/cli.py):
  - Home with KPI strip, clickable Run IDs, and Live Rerun (`/live`) link
  - Run Detail (`/runs/{id}/view`) with full run telemetry, metrics, twin links, and **embedded Rerun 3D Web Viewer `<iframe>`**
  - Version Comparison (`/compare`, `/api/compare`) with inline SVG charts
  - Benchmarks Leaderboard (`/benchmarks/view`)
  - Sim vs Real (`/simreal`, `/simreal/{id}`, `/api/simreal/{id}`) with circularity warning banners and inline SVG shift charts
  - Job Queue endpoint (`/api/jobs`)
- [x] Update [spec/api/openapi.yaml](../spec/api/openapi.yaml), add [cli/tests/test_platform.py](../cli/tests/test_platform.py), and run live Postgres + SeaweedFS integration verification.

### Step 4 — Phase 4 RL Policy Training & Benchmark Parity (`cli/fsw/rl.py`) ✅
- [x] Implement `fsw rl train`, `fsw rl eval`, and `fsw rl bench` using Stable-Baselines3 PPO on CPU over `fsw/Trackdrive-v0` (with procedural tracks, DAgger-style recovery warm-start, and cone-corridor centering shaping).
- [x] Export trained policy (`.zip` + zero-PyTorch pure-NumPy `.npz` weights + `.json` manifest) and provide `make_policy_controller(...)` compatible with `fsw run` and `fsw bench`.
- [x] Train a real PPO policy locally (`runs/models/ppo_trackdrive.{zip,npz,json}`), benchmark it side-by-side against the classical baseline (`bench-rl-ppo` vs `bench-2026-12-04-ocd`, both live in `/compare` and `/benchmarks/view`), and add [cli/tests/test_rl.py](../cli/tests/test_rl.py) (with `pytest.importorskip("stable_baselines3")` so lightweight GitHub CI stays green).

### Step 5 — Final Verification, Live Tablet UI Restart & Push ✅
- [x] Generate a rich 3D LiDAR demo run (`--record-lidar`) for immediate 3D Rerun inspection (`runs/r-2026-12-04-lidar-demo`, 0 cones hit, 0 off-course).
- [x] Run full `pytest -v cli/tests`, `ctest`, and `python3 spec/validate.py` inside `fsw-jazzy-dev`.
- [x] Restart the live LAN `fsw-ui` container exposing `:8080`, `:9090`, and `:9876`.
- [x] Commit, push to `origin/main`, and verify GitHub Actions CI is green.

---

## 4. Explicitly Deferred Workstreams

| Workstream | Status | Why Deferred & Re-entry Condition |
| --- | --- | --- |
| **Synthetic 3D LiDAR Dataset Exporter** | Delayed | Explicitly deprioritized in favor of Trackgen, Sim-vs-Real, Platform UI, and RL benchmarking. |
| **Phase 2 · CARLA 1.0 (UE5) Camera Renderer & 3D Assets** | Deferred | Requires ~130 GB disk + ≥32 GB RAM; dev host currently has 15 GB RAM. Resume after hardware upgrade. |
| **Phase 5 · Real-Time Jetson & Physical CAN HIL** | Deferred | Excluded from current sprint until target Jetson/vehicle hardware is connected. CPU-side CAN/ECU emulator & DBC codec are already implemented in [cli/fsw/ecu.py](../cli/fsw/ecu.py). |
| **Phase 6 · Community Public Benchmark Instance** | Future | Only started after at least two external FS teams adopt and co-maintain the workbench. |
