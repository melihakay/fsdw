# FS Workbench

An open-source, end-to-end development platform for Formula Student Driverless teams: develop, test, benchmark and compare a full autonomy stack in simulation and on the real car.

The core idea is the **run**: any execution of a stack version on a track (simulation, compute-in-the-loop, or the real vehicle), recorded as MCAP in one format and scored the same way.

## Status

Phase 0 (Foundations) — Interface Specification `v0.1.0` draft in progress.

## Repository Layout

FS Workbench uses a two-repo split so team stacks can depend on `fsw_msgs` without pulling the full platform:

- **`fsw_msgs`** (standalone ROS 2 interface repo; locally staged at `ros/src/fsw_msgs`, imported via [ros/fsw.repos](ros/fsw.repos))
- **`fsw`** (this repository):
  - `spec/` — Interface Specification v0.1.0 (topic contract, JSON Schemas, examples, OpenAPI draft, validator)
  - `ros/` — ROS 2 colcon workspace configuration and workbench ROS nodes
  - `core/` — Headless simulation core (Phase 1)
  - `cli/` — `fsw` CLI and static HTML report generator (Phase 1)
  - `docker/` — Lightweight development and simulator Dockerfiles
  - `docs/` — [System Design](docs/system-design.md)

## Quick Checks (Zero Build / Low Resource)

Validate all interface schemas and examples offline:

```bash
python3 spec/validate.py
```

## Resource-Safe Container Build (16 GB RAM Host)

When building `fsw_msgs` locally in Docker on Fedora (note `:z` for SELinux):

```bash
docker build -f docker/Dockerfile.jazzy-dev -t fsw-jazzy-dev docker/
docker run --rm -it --memory=6g \
  -v "$(pwd)/ros:/ws:z" \
  fsw-jazzy-dev \
  bash -c "source /opt/ros/jazzy/setup.bash && colcon build --parallel-workers 2 --packages-select fsw_msgs"
```

## Documentation

- [System Design](docs/system-design.md)
- [Formula Student Rules Reference](docs/rules-reference.md)
- [Interface Specification](spec/README.md)
- [ROS 2 Topic & QoS Contract](spec/topics.md)
