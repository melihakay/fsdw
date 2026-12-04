# FSDW — Formula Student Driverless Workbench

An open-source, end-to-end development platform for Formula Student Driverless teams: develop, test, benchmark and compare a full autonomy stack in simulation and on the real car.

The core idea is the **run**: any execution of a stack version on a track (simulation, compute-in-the-loop, or the real vehicle), recorded as MCAP in one format and scored the same way.

## Status

- **Phase 0 (Foundations)**, **Phase 1 (Headless C++20 Core, Open-Car-Dynamics RWD+LSD, 3D LiDAR, ROS 2 `fsdw_sim_node` + `fsdw_reference_stack`, official zstd MCAP, procedural FSG trackgen)**, **Phase 3 (Sim-vs-Real twin/replay pipeline, Postgres 16 + SeaweedFS S3 self-hosted platform, upgraded Web UI with embedded Rerun 3D viewer & live gRPC streaming)**, and **Phase 4 (In-process Gymnasium RL + PPO training & side-by-side benchmark parity)**: Complete and verified.
- **Explicitly deferred**: Synthetic 3D LiDAR dataset exporter, CARLA UE5 camera rendering/assets, Phase 5 real Jetson/CAN HIL, and Phase 6 community benchmark.
- See [Current Status & Next Steps](docs/status-and-roadmap.md) for the live tracker and details.

## Repository Layout

FSD Workbench uses a two-repo split so team stacks can depend on `fsdw_msgs` without pulling the full platform:

- **`fsdw_msgs`** (standalone ROS 2 interface repo; locally staged at `ros/src/fsdw_msgs`, imported via [ros/fsdw.repos](ros/fsdw.repos))
- **`fsdw`** (this repository):
  - `spec/` — Interface Specification v0.1.0 (topic contract, JSON Schemas, examples, OpenAPI draft, validator)
  - `ros/` — ROS 2 colcon workspace configuration and workbench ROS nodes
  - `core/` — Headless C++20 simulation core (Open-Car-Dynamics, `single-track-mf`, 3D LiDAR ray-caster, race control, pybind11)
  - `cli/` — `fsdw` CLI, MCAP recording/evaluation, Web UI, self-hosted Rerun 3D viewer, Gymnasium RL env
  - `deploy/` — Self-hosted `docker compose` stack (Postgres 16, SeaweedFS S3, Web UI, job worker)
  - `docker/` — Lightweight development and simulator Dockerfiles
  - `docs/` — [Architecture Diagrams](docs/architecture.md), [ADRs](docs/adr/README.md), [Status & Next Steps](docs/status-and-roadmap.md), [System Design](docs/system-design.md), [FS Rules Reference](docs/rules-reference.md)

## Quick Checks (Zero Build / Low Resource)

Validate all interface schemas and examples offline:

```bash
python3 spec/validate.py
```

## Resource-Safe Container Build (16 GB RAM Host)

Build the lightweight CPU-only Jazzy dev image (~1.5 GB) and compile `fsdw_msgs` + `core/` on Fedora (note `:z` for SELinux):

```bash
docker build --memory=6g -f docker/Dockerfile.jazzy-dev -t fsdw-jazzy-dev docker/

# Build and test fsdw_msgs
docker run --rm --memory=6g --user 1000:1000 -e HOME=/tmp \
  -v "$(pwd)/ros:/ws:z" fsdw-jazzy-dev \
  bash -c "source /opt/ros/jazzy/setup.bash && colcon build --parallel-workers 2 --packages-select fsdw_msgs --cmake-args -DBUILD_TESTING=ON && colcon test --packages-select fsdw_msgs"

# Build headless C++20 core (with Open-Car-Dynamics + 3D LiDAR) and run benchmark suite
./third_party/fetch_ocd.sh
docker run --rm --memory=6g --user 1000:1000 -e HOME=/tmp \
  -v "$(pwd):/repo:z" -w /repo fsdw-jazzy-dev \
  bash -c "cmake -S core -B core/build -DCMAKE_BUILD_TYPE=Release -DFSDW_ENABLE_OCD=ON && cmake --build core/build -j4 && ctest --test-dir core/build --output-on-failure && PYTHONPATH=cli:core/build python3 -m fsdw bench --seed 7"
```

### Python Gymnasium RL Environment (In-Process C++20, Zero ROS Overhead)

```python
import gymnasium as gym
import fsdw  # registers fsdw/Trackdrive-v0, fsdw/Skidpad-v0, fsdw/Acceleration-v0

env = gym.make("fsdw/Trackdrive-v0", obs="cone_map", track="random", seed=7)
obs, info = env.reset()
obs, reward, terminated, truncated, info = env.step(env.action_space.sample())
```

## Documentation

- [Architecture & Mermaid Diagrams](docs/architecture.md)
- [Architecture Decision Records (ADRs)](docs/adr/README.md)
- [Current Status & Next Steps](docs/status-and-roadmap.md)
- [System Design](docs/system-design.md)
- [Formula Student Rules Reference](docs/rules-reference.md)
- [Interface Specification](spec/README.md)
- [ROS 2 Topic & QoS Contract](spec/topics.md)
