# FSD Workbench — System Design

Dec 2, 2026 · @Melih Akay

## Overview

FSD Workbench is an open-source, end-to-end development platform for Formula Student Driverless teams: one place to develop, test, benchmark and compare a full autonomy stack in simulation and on the real car.

Its core idea is the **run**: any execution of a stack version on a track — in simulation, with the team's own compute in the loop, or on the real vehicle — recorded in one format and scored the same way. Simulation runs additionally carry ground truth.

**Goals**

- Let a team install the workbench and test perception, mapping, state estimation, planning and control in a realistic closed-loop simulation, one module at a time if needed (manual or auto-follow driving, mock perception).
- Let teams plug in the exact compute and sensor stack they race with (compute-in-the-loop).
- Generate labelled synthetic datasets and support reinforcement learning from the same simulator.
- Compare real test-day runs against simulation with the same stack version, compute and sensor configuration.
- Track stack versions, runs, datasets and benchmark results in one web interface.

**Users**

- FS Driverless team members working on any part of the stack.
- Team leads tracking progress across versions and test days.
- Optionally, a community instance hosting a public benchmark across teams.

**Non-goals**

- Writing a custom vehicle physics engine or game engine.
- Rebuilding generic tools that already exist (experiment tracking, bag viewers).
- Hardware-in-the-loop with real sensors (sensor HIL).

## Key design decisions

The workbench reuses proven open-source parts and writes only the glue, race logic and platform around them.

| Decision | Choice | Why |
| --- | --- | --- |
| ROS 2 distribution | Jazzy and Humble; one distro end to end per run | Jazzy is the reference; Humble covers JetPack 6 and Xavier teams. The two are not wire-compatible, so they never mix inside a run and no bridge is needed |
| Camera rendering and LiDAR | CARLA 1.0 (Unreal Engine 5) for cameras; LiDAR ray-cast against a track mesh in the headless core | Photoreal rendering, maintained, native ROS 2; FSDS is frozen on UE4/AirSim. Mesh ray-casting keeps LiDAR fast, exact and usable without UE5 |
| Vehicle dynamics | External engine; CARLA car teleported with physics off | No custom physics; racing-grade models instead of game physics |
| Default dynamics engine | TUMFTM Open-Car-Dynamics | Single-seater parameter sets, MF tyres, under 10 µs per step, ROS 2 and Python bindings |
| High-fidelity option | Project Chrono::Vehicle | Multibody suspension and load transfer when needed |
| Simulation core base | Extend PacSim (Elbflorace) | Competition logic, sensor models, track format, pluggable vehicle model already exist |
| Inertial and GNSS sensors | Generated from the dynamics model | CARLA's IMU samples at render rate and its GNSS noise is white only |
| Recording format | MCAP, identical topics in sim and on the car | One format makes sim and real directly comparable |
| Stack packaging | One multi-arch container image per stack version | Same image on x86 desktops and Jetson; versions are reproducible |
| Models | ONNX artifacts; TensorRT engines built on each device | Engines are tied to GPU model and TensorRT version |

The workbench builds and tests its simulator images and `fsdw_msgs` for both Jazzy and Humble. Humble teams maintain their own stack images, for Jetson and for x86 SIL runs (see Compute targets).

Hardware-in-the-loop stops at compute-in-the-loop: the team's real computer runs its stack against the simulator over Ethernet. Over CAN, the simulator can emulate the team's vehicle ECU (see CAN and ECU emulation). Sensor HIL is out of scope.

For detailed rationale on each major architectural choice, see the [Architecture Decision Records (ADRs)](adr/README.md).

## System architecture

The workbench has four layers: platform services, the simulation, one ROS 2 interface, and the team stack running in simulation or on the car. See [Architecture & Mermaid Diagrams](architecture.md) for sequence, state, data-pipeline, Sim-vs-Real, RL, and deployment diagrams.

```mermaid
flowchart TB
    Platform["Platform Services (CLI, Web UI, Rerun WASM + gRPC, Postgres, SeaweedFS S3, Worker)"]
    Sim["Headless C++20 Simulation Core (Orchestrator, Open-Car-Dynamics, Race Control, 3D LiDAR, IMU/GNSS)"]
    Iface["Canonical ROS 2 /fsdw Interface (fsdw_msgs — Jazzy or Humble) & Official zstd MCAP"]
    Stack["Team / Reference / RL Autonomy Stack (SIL or CIL)"]
    Car["Real Formula Student Vehicle (Remapped to /fsdw/*)"]

    Platform --> Sim
    Sim --> Iface
    Iface <--> Stack
    Car -->|"fsdw upload"| Iface
    Iface --> Platform
```

The platform starts simulation jobs and stores every recording. The team stack sees only the /fsdw topic interface (Jazzy or Humble), so the same image runs against the simulator or on the real car, and both paths produce MCAP runs in one format.

## Simulation core

The core runs headless, LiDAR included; CARLA is attached only when camera images are needed.

### Orchestrator

The orchestrator owns the simulation clock. In step-synced mode it waits for the stack's command for each control step, so a run gives the same result on any machine (clock modes: see Execution modes).

```python
# Step-synced mode (CI, benchmarks, RL): deterministic on any machine
while running:
    t = clock.now()
    publish_sensors(t)                            # all stamped with sim time t
    u = wait_for_command(stamp=t, budget=profile.compute_budget)
    if u is None:                                 # stack missed its virtual deadline
        u = last_cmd; log_deadline_miss(t)
    u = actuation.delay(u)                        # profile's compute + actuation delay
    for _ in range(SUBSTEPS):                     # 1 kHz dynamics
        x = dyn.step(u, 0.001)
        race.update(x, 0.001)
        inertial.update(x, 0.001)                 # IMU, wheel speeds, GNSS/INS
        lidar.cast_slice(x.pose_6dof)             # mesh ray-cast, per-point time
    if carla:                                     # cameras only
        carla.set_pose(x.pose_6dof, x.wheels)     # UE is left-handed: flip y
        carla.tick()
    clock.advance()
```

Camera frames are read from CARLA through its C++ client, post-processed once, and published straight onto `/fsdw/sensors/*`; CARLA's own ROS 2 publisher is not used, which avoids serialising large images twice.

### Dynamics backends

One interface, `step(controls, dt) → state + wheel states`, behind PacSim's `IVehicleModel`.

- **Open-Car-Dynamics** — default; single-seater parameters, MF tyres, drivetrain, steering actuator, aero and communication delays.
- **Chrono::Vehicle** — optional; multibody suspension, Pacejka/TMeasy tyres, JSON vehicle templates.
- **Team adapters** — e.g. a team with an IPG CarMaker licence plugs in its own model.

Actuation and compute delay are modelled in the dynamics, because synchronous mode would otherwise apply commands instantly. Body motion is part of the pose: pitch and roll come from the dynamics model when it provides them, otherwise quasi-statically from longitudinal and lateral acceleration and suspension stiffness, plus seeded road-roughness excitation. The full 6-DOF pose drives both the LiDAR ray-caster and CARLA, so the horizon is never artificially flat.

### Race control

Race control is the referee. It reads ground truth from the dynamics, never from CARLA.

- Missions: acceleration, skidpad, autocross, trackdrive, plus inspection and EBS tests.
- AS state machine: off → ready → driving → finished or emergency; go signal; RES and EBS handling.
- Timing-line crossings interpolated between substeps; sector and lap times.
- Cone hits (car footprint vs cone circles) and off-course detection; knocked cones are toppled in CARLA so perception sees them.
- Stop-after-finish checks, DNF timeouts, final report and discipline score.
- Penalties and timeouts come from a rules YAML per competition (FSG, FSUK, FS-AI).

### Sensor models

| Sensor | Source | Model |
| --- | --- | --- |
| IMU | Dynamics, 1 kHz | True specific force and body rates; white noise plus bias random walk from Allan-variance datasheet parameters |
| Wheel speeds, steering angle, motor torque | Dynamics | Rate, dead time and noise per signal (PacSim model) |
| GNSS / INS | Dynamics | RTK state machine (fixed, float, standalone, no fix); bias + first-order Gauss–Markov drift + white noise per state; latency, 10–20 Hz, lever arm, dual-antenna heading; parameters fitted from a real static log |
| LiDAR | Headless mesh ray-caster (Embree, OptiX or Warp) | Scene built from the same track file and cone models as the CARLA scene; per-point timing from the 1 kHz 6-DOF pose (exact motion distortion); stripe intensity and retro-reflective blooming from a material map; beam pattern per sensor preset. CARLA's ray-cast LiDAR is kept only as a cross-check |
| Camera | CARLA render via the C++ client + post-processing | Real lens calibration and noise model applied once in post; rolling shutter optional |
| Mock perception | Ground truth | Cone detections with range-dependent noise, misses and false positives; for planning and control work without rendering |

Every noise model is seeded, and the seed is stored in the run record.

### Fault injection and track clutter

Scenario files can script faults and add clutter, so perception and safety logic meet realistic failures.

- **Faults** (timed or random, seeded): RTK dropout or fix downgrade, GNSS outage, camera freeze or black frames, LiDAR packet loss, IMU spike, actuator lag spike, wheel-speed sensor failure, RES trigger.
- **Clutter**: barriers, tents, marshals, painted lines, cone boxes, shadows and sun glare (camera), retro-reflective cone blooming (LiDAR).
- Each injected fault is recorded as a race event, so its effect shows up in the run report.

## Driving and perception modes

Two independent switches set up a session: who drives the car, and what the team stack receives. Both can be changed at runtime.

### Who drives

| Mode | Behaviour | Typical use |
| --- | --- | --- |
| Manual | Keyboard, gamepad or steering wheel through `/fsdw/sim/manual_command`; limits from the vehicle profile | Exploring a track, targeted data collection, checking perception by eye |
| Auto-follow | Built-in follower drives the track centreline on ground truth at a set speed, indefinitely, until stopped | Long unattended perception, SLAM and state-estimation sessions, especially compute-in-the-loop |
| Autonomous | The team stack's `/fsdw/control/command` drives | Full-stack runs and benchmarks |

**Auto-follow details**

- Path: the centreline from the track file, or midpoints of matched blue and yellow cone pairs.
- Controller: pure pursuit on the ground-truth pose; speed = min(target speed, curvature limit from a lateral-acceleration cap). Target speed and cap are set at runtime.
- Closed tracks loop forever; skidpad repeats its figure-eight; acceleration resets to the start after the finish.
- Optional seeded lateral offset and speed variation, so estimators see more than one line.
- Stops on `/fsdw/sim/stop` or from the web UI. Race control counts laps but gives no score.
- While manual or auto-follow drives, the team stack's commands are recorded but not applied.

### What the stack receives

| Mode | Published to the stack | Replaces | Typical use |
| --- | --- | --- | --- |
| Raw sensors | Camera, LiDAR, IMU, GNSS, vehicle signals | — | Perception, SLAM, full stack |
| Mock perception | `/fsdw/mock/perception/cones`: detections from ground truth with configurable range-dependent noise, misses, false positives and colour errors | Team perception | Mapping, planning, control |
| Mock state | `/fsdw/mock/estimation/odometry` and `/fsdw/mock/mapping/cones`: ground-truth pose and map, optionally noised | Team perception, state estimation and mapping | Planning and control |

Mock topics live in their own namespace, so they never collide with team topics; the team remaps its downstream module's input to them. Raw sensors keep publishing in mock modes, so recordings stay complete.

**Common combinations**

- Auto-follow + raw sensors + compute-in-the-loop: perception and state estimation on the real Jetson for hours, with no controller needed.
- Autonomous + mock state: control tuning in isolation.
- Autonomous + mock perception: planning and control with realistic detection noise.
- Manual + raw sensors: quick checks and targeted data collection.

Every run records its drive mode and perception mode. Stack benchmarks count only autonomous runs on raw sensors; module benchmarks may use mock modes and are labelled as such.

## Execution modes

Two levels cover the workbench's scope: software-in-the-loop and compute-in-the-loop. Compute-in-the-loop can also run over CAN against an emulated vehicle ECU; sensor hardware-in-the-loop is out of scope.

The simulator has three clock modes, each recorded in the run:

- **Step-synced** — a step barrier: each control step waits for the stack's command stamped for that step, up to a virtual deadline, then applies the vehicle profile's compute and actuation delay. Missed deadlines hold the last command and are logged. Results are identical on any machine. Used for CI, benchmarks, datasets and RL.
- **Paced** — `/clock` advances at a fixed real-time factor (for example 0.5× or 1.0×) and the stack runs asynchronously; every command later than the configured budget is logged as a deadline miss. Used for everyday SIL, so a slow sim never hands the stack more compute time than the car would.
- **Real time** — wall-clock pacing for a real computer that cannot pause (compute-in-the-loop). Rendering must keep up with sensor rates, so this mode uses a rendering budget (fewer, smaller cameras) or mock perception; LiDAR comes from the headless ray-caster.

| Level | Where the stack runs | Interface | What it catches |
| --- | --- | --- | --- |
| SIL | Stack container on the sim PC (x86) | ROS 2 on the same host; optional virtual CAN (`vcan`) to the ECU emulator | Logic, integration, regressions |
| Compute-in-the-loop | Stack on the team's real computer (Jetson) | ROS 2 over a dedicated wired Ethernet link; PTP or chrony clock sync; real-time clock mode | Compute latency, GPU throughput, thermal throttling, DDS over the network |
| Compute-in-the-loop + CAN | Same, with actuation and vehicle state over CAN | USB-CAN adapter between the Jetson and the sim PC; ECU emulator on the sim side | The team's CAN driver, ECU protocol, AS state machine and EBS logic |

For compute-in-the-loop, both machines run the same ROS 2 distro and domain, and DDS (CycloneDDS or Zenoh) is tuned for large messages with configs shipped by the workbench. One raw 1920×1200 RGB camera at 20 Hz needs about 140 MB/s (1.1 Gbit/s), more than 1 GbE carries, so each sensor preset declares its network requirement:

| Network preset | Link | Camera transport | Fits |
| --- | --- | --- | --- |
| `mock` | 1 GbE | None (mock perception) | Planning and control |
| `lidar_compressed_cam` | 1 GbE | Hardware-encoded H.264 or JPEG | LiDAR + 1–2 cameras |
| `raw_single_cam` | 2.5 GbE | Raw | LiDAR + 1 raw camera |
| `raw_multi_cam` | 10 GbE | Raw | LiDAR + several raw cameras |

Compressed transport adds coding artefacts the car's raw path does not have; the run records which transport was used.

Auto-follow is the usual driver for compute-in-the-loop perception and state-estimation work (see Driving and perception modes). A run records its level and clock mode.

## CAN and ECU emulation

In CAN mode the team's stack talks to an emulated vehicle ECU exactly as it talks to the real one, so its CAN driver, protocol handling and AS state machine are tested before the car is touched.

**How it works**

1. The simulator exposes vehicle state (wheel speeds, steering angle, AS state, EBS, RES, mission) and accepts actuation requests through an internal ECU interface.
2. An **ECU emulator plugin** sits between that interface and a CAN bus. It encodes simulator state into the team's CAN frames and decodes the team's command frames into actuation requests.
3. The bus is virtual CAN (`vcan`) for SIL, or a physical bus through a USB-CAN adapter (SocketCAN) for compute-in-the-loop.
4. In CAN mode the stack does not use `/fsdw/control/command`; the emulator still mirrors decoded commands onto `/fsdw/ecu/*` so recordings stay comparable with ROS-mode runs.

**What teams implement**

- A DBC file describing their real ECU's messages.
- A small plugin (Python or C++) for behaviour the DBC cannot express: the ECU's AS state machine, EBS sequence, watchdogs and heartbeats, torque and steering-rate limits, and fault responses.
- The workbench supplies the plugin API, DBC encoding and decoding, bus timing (cycle times, jitter, frame loss), a reference ECU with a sample DBC, and CI tests that replay a real CAN log against the emulator.

**Topics in CAN mode**

| Topic | Content |
| --- | --- |
| `/fsdw/ecu/rx_command` | Commands decoded from the team's CAN frames |
| `/fsdw/ecu/state` | Emulated ECU state (AS state, EBS, faults) |
| `/fsdw/ecu/bus_stats` | Cycle times, missed frames, error frames |

The emulator's fidelity is the team's responsibility: it represents their ECU only as well as their DBC and plugin do.

## Runs and data platform

Every run produces one MCAP recording plus a metadata record, whether it came from simulation, HIL or the car.

### The run

A run is identified by what produced it:

- **Stack version** — git SHA plus image digest per platform.
- **Vehicle profile version** — sensors, extrinsics, dynamics, compute target.
- **Source** — SIL, compute-in-the-loop or vehicle; clock mode; drive and perception modes; ROS 2 distro; simulator and dynamics backend versions.
- **Scenario** — track, discipline, weather and lighting, noise seeds.
- **Platform** — CPU architecture, GPU, JetPack or driver, TensorRT version.

Sim runs and car runs use identical topic names. Sim runs add `/ground_truth/*` topics: vehicle state, cone map with IDs, per-sensor labels.

### Storage

Storage starts as plain files and grows into services only when car runs need side-by-side comparison.

| Store | Holds | From |
| --- | --- | --- |
| Local run directory | `run.mcap`, `metadata.json`, static HTML report | Phase 1 |
| Content-addressed manifests | Immutable dataset exports in a flat directory or S3 prefix, tracked by a SHA-256 manifest (simulator version, config hash, seed, file list) | Phase 2 |
| Postgres | Runs, versions, vehicle profiles, metrics, benchmark results, manifests, lineage | Phase 3 |
| S3-compatible object store (SeaweedFS) | MCAP recordings, reports, dataset files, ONNX models | Phase 3 |
| MLflow | Training experiments, linked from runs and datasets | Phase 4 |
| lakeFS | Optional, for teams that want branching datasets | Optional |

### Recording profiles

Every run picks one profile, so recordings do not exhaust the storage budget.

| Profile | Records | Typical use |
| --- | --- | --- |
| `ci_minimal` | States, controls, module outputs, race events, ground truth | CI and benchmarks |
| `debug_compressed` | + compressed cameras, zstd LiDAR | Everyday debugging |
| `dataset_full` | + lossless frames, masks, 3D labels | Dataset generation |

### Car-run ingest

After a test day, `fsdw upload` imports the MCAP files. It reads the stack version from the container labels and attaches the vehicle profile, then runs a pre-ingest audit before computing metrics:

- Timestamp monotonicity per topic and duplicate or out-of-order messages.
- Inter-sensor clock skew against the IMU and GNSS time base.
- Drop rates against each sensor's nominal rate.
- Missing required topics for the chosen recording profile.

Runs that fail the audit are stored but flagged, and excluded from comparisons.

### Synthetic datasets

A dataset job runs the simulator over a randomisation config and exports frames with labels generated from ground truth.

- Randomised: track layouts, weather, lighting, cone wear and knocked-over cones, sensor noise, mounting tolerances.
- Camera labels: 2D boxes (FSOCO-compatible), instance masks.
- LiDAR labels: per-point class and cone ID, 3D boxes.
- Also exported: poses, the cone map and calibration.
- 3D labels follow a nuScenes-style schema.

Each dataset is an immutable export with a SHA-256 manifest recording the simulator version, config, seeds and file list.

## Reinforcement learning

The headless core is wrapped as a Gymnasium environment, so Stable-Baselines3 and RLlib work without changes.

- **Speed** — without rendering, the core runs far faster than real time and parallelises to many instances per machine. Training calls the dynamics and race control in-process through pybind11, bypassing ROS 2 entirely; ROS 2 wraps a trained policy only for deployment and benchmarks.
- **Observation modes** — ground-truth state; cone map in the vehicle frame; mock perception detections; raw camera or LiDAR (needs CARLA, one instance per GPU).
- **Actions** — steering and longitudinal command in the same units as the ROS 2 control interface, so a trained policy deploys unchanged.
- **Rewards** — supplied by race control: progress along the centreline, cone-hit and off-course penalties, lap completion, mission completion.
- **Episodes** — deterministic reset from a seed; track sampled from the public set or the procedural generator; done on finish, DNF or timeout.
- **Evaluation** — a trained policy is packaged as a stack version and benchmarked like any other.

```python
import gymnasium as gym
import fsdw

env = gym.make("fsdw/Trackdrive-v0", obs="cone_map", track="random", seed=7)
obs, info = env.reset()
obs, reward, terminated, truncated, info = env.step(env.action_space.sample())
```

## Sim-vs-real comparison

Every test day gets a digital twin, so a real run can be compared with simulation of the same track, stack version and sensor stack.

1. **Twin track** — built from the layout the team set out (skidpad and acceleration are standard; autocross and trackdrive from the team's own plan), or from the team's SLAM map of the run exported as a track file. Surveying every cone with GNSS is deferred: it is slow and impractical at most test days.
2. **Closed-loop comparison** — run the same stack version on the twin track; compare lap times, trajectories, speed profiles, penalties and module metrics against the real run.
3. **Log replay (re-simulation)** — drive the sim car along the pose recorded on the car (INS/RTK). The renderer and LiDAR ray-caster produce synthetic sensor data along exactly that path, giving a frame-by-frame measure of the sensor sim-to-real gap.
4. **Dynamics check** — feed the logged controls into the dynamics model open-loop and compare predicted with real states.

When the twin comes from the team's own SLAM map, perception and mapping comparisons against it are partly circular; the report marks them as such.

The comparison report treats sim-to-real as a distribution-shift problem: per-module metric deltas, plus shift statistics between real and synthetic sensor data.

A useful validation method is to run the same state estimator on real and simulated data and compare its outputs, rather than comparing raw sensor streams.

### System identification

Dynamics parameters are fitted from a standard manoeuvre set recorded on the car, with a fitting script shipped by the workbench:

1. Coast-down (rolling resistance and aero drag).
2. Straight-line acceleration and braking steps.
3. Steady-state skidpad at increasing speeds (understeer gradient, lateral grip).
4. Step-steer at several speeds (yaw-rate gain, response time).
5. Sine or swept steer (transient response).

The fitted parameter set is versioned with the vehicle profile, and every later car run re-checks it through the open-loop dynamics check.

## Evaluation and benchmarks

Every run is scored at two levels: the whole stack by discipline score, and each module against ground truth where it exists.

**Stack level**

- Discipline scores in the official style for acceleration, skidpad, autocross and trackdrive, computed by race control.
- A public track set for development and a hidden benchmark set, so teams cannot overfit.
- Every pull request runs the headless benchmark suite in CI and posts scores per discipline.

**Module level**

| Module | Sim metrics (ground truth) | Real-run metrics |
| --- | --- | --- |
| Perception | Precision and recall by range, colour classification accuracy, cone position error | Consistency with the team's own map across laps (no cone survey yet) |
| SLAM and state estimation | Trajectory error (ATE/RPE), map cone error, filter consistency (NEES) | INS/RTK pose as pseudo-ground truth where available; loop-closure and cross-lap map consistency |
| Planning | Boundary violations, centreline deviation | Penalties recorded on the day |
| Control | Lateral and heading tracking error | Same, against the planned path |
| Whole stack | Lap time, penalties, DNF rate | Lap time, penalties |

**Metric definitions**

- **Cone matching** — Hungarian assignment per frame (perception) or per map (mapping) with a configurable distance gate; a match counts as a true positive only if the colour also matches, and colour errors are reported separately.
- **Trackdrive** — the first lap (exploration and mapping) is scored separately from the racing laps.
- **NEES** — computed only when the stack publishes covariances; otherwise reported as unavailable, never as zero.
- **Inspection and EBS tests** — pass criteria (state sequence, timing, stopping behaviour) live in the rules YAML per competition and are checked by race control.

**Two kinds of score**

- **Functional scores** are valid from any platform.
- **Timing scores** count only from compute-in-the-loop runs on the target hardware, because a desktop GPU is far faster than a Jetson.

Until a Jetson is connected, per-node latencies measured once on the device can be injected as delays into SIL runs.

## Web interface

On login, a team sees its latest car runs and sim runs side by side, with benchmark scores per stack version below.

```mermaid
flowchart LR
    Home["Home (Latest Sim & Car Runs + Live Rerun)"] --> RunDetail["Run Detail (Metrics + Embedded Rerun 3D)"]
    Home --> Compare["Version Comparison (Regression Charts)"]
    Home --> Benchmarks["Benchmarks (Discipline Leaderboard)"]
    Home --> SimReal["Sim vs Real (Twin & Replay Deltas)"]
```

Ground truth exists only for sim runs; car runs are scored on lap times, penalties and consistency metrics.

**Entities**

- Team, vehicle profile, stack version (git SHA + image digests), run (SIL, compute-in-the-loop or vehicle), track, dataset, training job, benchmark result.

**Views**

1. **Home** — latest vehicle and sim runs, latest benchmark scores.
2. **Run detail** — race report, penalties, module metrics, embedded MCAP playback, link to the matching twin run.
3. **Version comparison** — per-discipline and per-module regression charts across stack versions.
4. **Sim vs real** — a test day's real runs next to their twin and replay runs, with metric deltas and shift statistics.
5. **Benchmarks** — public and hidden suite scores; leaderboard on a community instance.
6. **Datasets** — lakeFS versions, lineage, label statistics, sample browser.
7. **Training** — links into MLflow experiments, tied to the datasets they used.

**Not rebuilt here**

- Training experiment tracking stays in MLflow.
- Bag playback uses Rerun (MIT / Apache-2.0), embedded via its self-hosted WebAssembly web viewer (with native MCAP support; MCAP stays the canonical recording format so desktop Lichtblick/Foxglove also works).

**Deployment**

- Phases 1–2 need no services: the CLI writes a static HTML report per run and exports/streams runs to the self-hosted Rerun web viewer. From Phase 3, self-hosted per team: one `docker compose` with simulator, orchestrator, Postgres, object store, web app and job runner (a simple queue; Ray only if training jobs need it).
- Optional community instance with a public leaderboard; submitted containers run sandboxed with compute quotas.

## Interfaces

Five contracts make the workbench a platform: the ROS 2 topics, the vehicle profile, the run metadata, the track and rules files, and the platform API. They are versioned together as the interface spec and frozen before most code is written.

### ROS 2 topic naming schema (`fsdw_msgs`, Jazzy and Humble)

Every workbench topic lives under `/fsdw`, grouped by who publishes it. The real car uses the same names through launch-file remapping, so sim and car recordings line up topic for topic.

**Rules**

- Pattern: `/fsdw/<domain>/<component>/<stream>`, all lowercase snake\_case.
- Sensor topics use the sensor's name from the vehicle profile as the component, type first: `lidar_main`, `camera_front_left`, `imu_main`, `gnss_main`. The same name is the sensor's TF frame.
- SI units, angles in radians, REP-103 axes (x forward, y left, z up).
- Stamps = measurement time: sim time in synchronous mode, synced wall time in compute-in-the-loop. LiDAR points carry a per-point `t` offset for de-skewing.
- QoS: sensors use SensorDataQoS (best effort); commands are reliable, depth 1; mission, state and static data are reliable and transient-local.
- Standard `sensor_msgs`, `nav_msgs` and `geometry_msgs` where they fit; `fsdw_msgs` only for FS-specific data. `fsdw_msgs` is identical in both distros.

**Topic map**

| Domain | Topic | Type | From → to |
| --- | --- | --- | --- |
| Sensors | `/fsdw/sensors/<lidar>/points` | `sensor_msgs/PointCloud2` | sim or driver → stack |
| Sensors | `/fsdw/sensors/<camera>/image_raw`, `.../camera_info` | `sensor_msgs/Image`, `CameraInfo` | sim or driver → stack |
| Sensors | `/fsdw/sensors/<imu>/data` | `sensor_msgs/Imu` | sim or driver → stack |
| Sensors | `/fsdw/sensors/<gnss>/fix`, `.../velocity`, `.../heading`, `.../status` | `NavSatFix`, `TwistWithCovarianceStamped`, `fsdw_msgs/GnssHeading`, `fsdw_msgs/GnssStatus` (RTK state) | sim or driver → stack |
| Vehicle | `/fsdw/vehicle/wheel_speeds`, `/fsdw/vehicle/steering_angle` | `fsdw_msgs/WheelSpeeds`, `fsdw_msgs/SteeringAngle` | sim or VCU → stack |
| Vehicle | `/fsdw/vehicle/state` | `fsdw_msgs/VehicleState` (AS state, EBS, RES, ASMS) | sim or VCU → stack |
| Mission | `/fsdw/mission/state` | `fsdw_msgs/Mission` (discipline, go signal) | sim or VCU → stack |
| Control | `/fsdw/control/command` | `fsdw_msgs/ControlCommand` (steering angle, drive torque or acceleration, brake) | stack → sim or VCU |
| Control | `/fsdw/as/status` | `fsdw_msgs/AsStatus` (ready, finished, emergency request) | stack → sim or VCU |
| Module outputs | `/fsdw/perception/cones` | `fsdw_msgs/ConeArray` (base\_link frame) | stack → recorder, evaluation |
| Module outputs | `/fsdw/estimation/odometry` | `nav_msgs/Odometry` | stack → recorder, evaluation |
| Module outputs | `/fsdw/mapping/cones` | `fsdw_msgs/ConeArray` (map frame) | stack → recorder, evaluation |
| Module outputs | `/fsdw/planning/path`, `/fsdw/planning/trajectory` | `nav_msgs/Path`, `fsdw_msgs/Trajectory` (path + speed profile) | stack → recorder, evaluation |
| Mock | `/fsdw/mock/perception/cones`, `/fsdw/mock/estimation/odometry`, `/fsdw/mock/mapping/cones` | Same types as the module outputs | sim → stack, mock modes only |
| Ground truth | `/fsdw/ground_truth/odometry`, `/fsdw/ground_truth/cones`, `/fsdw/ground_truth/track/centerline` | `nav_msgs/Odometry`, `fsdw_msgs/ConeArray`, `nav_msgs/Path` | sim → recorder only |
| Ground truth | `/fsdw/ground_truth/labels/<sensor>/...` | `fsdw_msgs` label types | sim → recorder only |
| Race control | `/fsdw/race/state`, `/fsdw/race/events`, `/fsdw/race/laps` | `fsdw_msgs` | sim → recorder, UI |
| Sim control | `/fsdw/sim/manual_command`, `/fsdw/sim/status` | `fsdw_msgs/ManualCommand`, `fsdw_msgs/SimStatus` | UI, gamepad ↔ sim |
| Global | `/clock`, `/tf`, `/tf_static` | standard | sim and stack |

Module outputs are optional, but each one a team publishes unlocks that module's metrics on both sim and car runs.

**Sim control services**

| Service | Arguments |
| --- | --- |
| `/fsdw/sim/set_drive_mode` | `manual` · `auto_follow` · `autonomous` |
| `/fsdw/sim/set_perception_mode` | `raw` · `mock_perception` · `mock_state` |
| `/fsdw/sim/set_target_speed` | Speed in m/s and lateral-acceleration cap for auto-follow |
| `/fsdw/sim/reset`, `/fsdw/sim/pause`, `/fsdw/sim/stop` | Optional track and seed for reset |

**Frames**

- `map` = track origin; `odom`; `base_link` = rear-axle centre at ground level; one frame per sensor, named as in the vehicle profile.
- The simulator publishes `/tf_static` for sensors from the profile extrinsics. The team's estimator owns `map → odom → base_link`.
- Ground truth uses its own `gt_base_link` frame, so the two TF trees never clash.

During benchmark runs, the runner inspects the ROS graph and fails the run if the stack subscribes to `/fsdw/ground_truth/*` or `/fsdw/race/*`.

### Vehicle profile

One versioned YAML file per car, used by the simulator and as the car's calibration.

```yaml
profile: team-x/car-2027
version: 3
ros_distro: jazzy               # or humble; one distro per run
compute:
  target: jetson-agx-orin-64gb
  jetpack: "7.2"
  network_preset: lidar_compressed_cam
sensors:
  - name: lidar_main
    type: lidar
    model: hesai-at128          # beam pattern + rate preset
    rate_hz: 10
    extrinsics: {x: 1.65, y: 0.0, z: 0.35, roll: 0, pitch: 0, yaw: 0}
  - name: imu_main
    type: imu
    rate_hz: 500
    noise: {gyro_arw: ..., gyro_bias_rw: ..., accel_vrw: ..., accel_bias_rw: ...}
  - name: gnss_main
    type: gnss
    rate_hz: 20
    rtk: true
    lever_arm: {x: 0.2, y: 0.0, z: 1.0}
dynamics:
  backend: open-car-dynamics
  parameters: params/car-2027.yaml
  tyre: params/tyre-generic-mf52.yaml   # TTC fits stay private to the team
actuation:
  steering_delay_ms: ...
  brake_delay_ms: ...
ecu:
  mode: can                             # ros | can
  dbc: can/team-x-vcu.dbc
  emulator: ecu/team_x_vcu.py           # team-written plugin
  bus: vcan0                            # or can0 via USB-CAN to the Jetson
recording_profile: debug_compressed
```

### Run metadata

```json
{
  "run_id": "r-2027-04-12-0031",
  "source": "sim", "loop": "compute", "clock": "realtime", "ros_distro": "jazzy",
  "drive_mode": "auto_follow", "perception_mode": "raw",
  "ecu": "can", "recording": "debug_compressed", "spec_version": "1.0.0",
  "stack": {"git_sha": "9f3c1a2", "image_digest": {"arm64": "sha256:..."}},
  "vehicle_profile": {"id": "team-x/car-2027", "version": 3},
  "scenario": {"track": "fsg-2026-autocross", "discipline": "autocross", "weather": "clear", "seed": 7},
  "platform": {"arch": "arm64", "gpu": "Orin", "jetpack": "7.2", "tensorrt": "10.16"},
  "simulator": {"version": "0.3.0", "dynamics": "open-car-dynamics", "carla": "1.0"},
  "artifacts": {"mcap": "s3://runs/r-2027-04-12-0031.mcap", "report": "s3://..."}
}
```

### Track and rules files

- **Track** — YAML with cone positions, colours and sizes, timing lines, start zone and origin. Importers for FSSIM, PacSim and eufs formats, plus an export of the team's SLAM map.
- **Rules** — YAML per competition and year: penalty times, timeouts, scoring formulas, mission parameters. Values come from that competition's handbook.

### Platform API and CLI

| Endpoint | Purpose |
| --- | --- |
| `POST /runs`, `PUT /runs/{id}/artifacts` | Register a run and upload its MCAP and report |
| `GET /runs?source=&stack=&track=` | List and filter runs |
| `POST /jobs` | Start a sim run, benchmark suite, dataset job or replay |
| `GET /benchmarks/{suite}` | Scores per stack version and discipline |
| `GET /datasets`, `GET /stack-versions` | Browse datasets and versions |

The `fsdw` CLI wraps the API: `fsdw run`, `fsdw bench`, `fsdw dataset`, `fsdw upload`, `fsdw replay`.

### Schema versioning

The interface spec (`fsdw_msgs`, topic map, vehicle profile, run metadata, track and rules formats) carries one semantic version.

- **Patch** — documentation and fixes only.
- **Minor** — new optional fields, topics or messages; existing stacks and recordings keep working.
- **Major** — renamed or removed fields or topics, or changed meaning; ships with a migration script for recordings and vehicle profiles, at most once per season.
- Every MCAP stores the spec version and embeds its message definitions, so old runs stay readable.
- The Jazzy and Humble builds of `fsdw_msgs` come from the same `.msg` sources and are tested in one CI matrix.

## Compute targets and packaging

JetPack 7.2 on Orin or Thor is the reference target: Ubuntu 24.04, native Jazzy, and standard arm64 (SBSA) CUDA containers, so one multi-arch image serves desktops and cars.

### Support tiers

| Tier | Platform | Host software | ROS 2 | Stack images |
| --- | --- | --- | --- | --- |
| 1 | Jetson AGX Thor, T5000, T4000 | JetPack 7.x | Jazzy, native | Built by teams from workbench base images; base images tested in CI |
| 1 | Jetson AGX Orin, Orin NX, Orin Nano (incl. Super) | JetPack 7.2+ | Jazzy, native | Same |
| 1 | x86\_64 + NVIDIA GPU (dev and sim PCs) | Ubuntu 24.04 | Jazzy | Same |
| 2 | Jetson Orin family | JetPack 6 (Ubuntu 22.04) | Humble, native | Team-maintained, for Jetson and for x86 SIL runs |
| 2 | Jetson AGX Xavier, Xavier NX | JetPack 5 (Ubuntu 20.04), maximum available | Humble, built from source in a container | Team-maintained; community template |
| 2 | x86\_64 + NVIDIA GPU | Ubuntu 22.04 | Humble | Team-maintained |
| — | Original Jetson Nano, TX2 | JetPack 4 | — | Out of scope |

For Humble teams, the workbench still ships and tests its own simulator images and `fsdw_msgs` for Humble, so a Humble run is Humble end to end.

### Multi-arch images

- One Dockerfile with `ARG BASE_IMAGE`; the default is a standard CUDA/TensorRT base with Jazzy.
- `docker buildx` builds `linux/amd64` and `linux/arm64` natively (GitHub arm64 runners or a team Jetson as a self-hosted runner) and merges them under one tag.
- The workbench ships base images (`fsdw-base:jazzy-cuda13`), simulator images for both distros, and a reusable CI workflow.

### Models and TensorRT engines

- Models are stored as ONNX with metadata, never baked into images as engines.
- On first start, the container builds the engine for the GPU it finds and caches it, keyed by model hash, GPU, TensorRT version and precision.
- Desktops build the same precision (FP16, or INT8 with a shared calibration cache) so sim perception matches the car numerically.
- Only engines built locally or received from a trusted source are loaded, because engine files contain executable code.

```bash
GPU=$( (nvidia-smi --query-gpu=name --format=csv,noheader 2>/dev/null \
        || tr -d '\0' </proc/device-tree/model) | head -1 | tr ' ' '_')
TRT=$(python3 -c 'import tensorrt as t; print(t.__version__)')
KEY=$(sha256sum /models/cones.onnx | cut -c1-16)_${GPU}_trt${TRT}_fp16
ENGINE=/cache/engines/${KEY}.plan
[ -f "$ENGINE" ] || trtexec --onnx=/models/cones.onnx --fp16 --saveEngine="$ENGINE"
exec ros2 launch stack bringup.launch.py engine:="$ENGINE"
```

## Related simulators

No existing simulator covers Formula Student end to end, but R-CARLA and TUM's work show that the chosen architecture (CARLA sensors, external dynamics, physics off) works and closes much of the sim-to-real gap.

| Simulator | How it handles physics | Compared with this design |
| --- | --- | --- |
| [R-CARLA](https://arxiv.org/abs/2506.09629) (ForzaETH, open source) | CARLA physics disabled; an external model (default: dynamic single-track with Pacejka tyres; Simulink or learned models can plug in) computes each state over ROS, and the pose is sent to CARLA | Same architecture. Its digital-twin framework cut the sim-to-real gap by 42% for dynamics and 81–82% for sensors (1:10 car and 1:2 go-kart). Wrote a custom IMU because CARLA's depends on velocity states that are not updated. No FS assets or race logic; single-track model by default |
| [AWSIM](https://autonomalabs.github.io/AWSIM) + Autonoma (Indy Autonomous Challenge) | Unity simulator; Autonoma adds vehicle, tyre, suspension and aero models of the IAC car | Proven in a real competition and lighter than UE5. Indy car only; the competition build is an executable for registered teams, so the racing models are not fully open |
| [Autonoma AutoVerse](https://autonoma.ai/resources/a2rl-breakthroughs) (A2RL SIM-Sprint) | Commercial digital twin with high-fidelity vehicle dynamics and multi-agent racing | Strong, but commercial and cloud-hosted; not extensible by teams |
| [F1TENTH gym](https://arxiv.org/pdf/2402.18558) | 2D; CommonRoad single-track model with slip angle and friction, kinematic below 0.1 m/s | Very fast and RL-friendly, like the headless core; no camera or 3D LiDAR |
| [Assetto Corsa Gym](https://arxiv.org/abs/2407.16680) (NeurIPS 2024); [AARK](https://arxiv.org/abs/2410.00358) | Physics of the commercial racing game, accessed through its plugin interface; Gym and ROS 2 | 178 cars, 19 laser-scanned tracks and a large human-driving dataset. Closed physics, game licence, Windows; no realistic LiDAR or FS tracks |
| [BeamNG.tech](https://documentation.beamng.com/beamng_tech/) | Proprietary soft-body (node-beam) physics; camera, LiDAR, ultrasonic and IMU sensors | Rich physics including deformation. Proprietary (free academic licence on request); an FS car needs its own vehicle format; ROS 2 bridge tested on Foxy and Humble |
| [Learn-to-Race](https://arxiv.org/abs/2103.11575) / Arrival simulator | Arrival's racing simulator with its own dynamics; SIL and HIL | Access was by request; Arrival has since gone out of business as far as known. Effectively unavailable |
| TUM [Open-Car-Dynamics](https://arxiv.org/abs/2602.07984) (IAC and A2RL winners) | Multibody-capable model, validated against IAC race data from Monza (June 2023) | The default dynamics engine of this design, so its validation carries over |

**Consequences for this design**

- Reuse before writing: study R-CARLA's CARLA plugin, custom IMU and digital-twin pipeline, and invite ForzaETH to collaborate.
- Keep rendering behind an interface. If CARLA UE5 is too heavy for typical team hardware, AWSIM (Unity) is the realistic fallback renderer.
- Closed simulators (BeamNG, Assetto Corsa) are useful for research comparisons, not as the platform.

## Development requirements

The headless core and platform need only a modest Linux PC. CARLA work needs a strong GPU and 32 GB of RAM, and making assets needs a source build of Unreal Engine with its editor.

### Hardware

| Work | GPU | RAM | Notes |
| --- | --- | --- | --- |
| Headless core, platform, web, CI | Not needed | 16 GB | CPU-only, in Docker |
| CARLA runtime (packaged, in Docker) | NVIDIA RTX 30-series or newer; CARLA recommends 16 GB VRAM or more | 32 GB recommended | CARLA targets Ubuntu 22.04+; other distros via Docker |
| Unreal Editor + CARLA source build (car, cones, test-area map) | Same | 32 GB minimum, 64 GB comfortable (estimate) | Ubuntu 22.04+ only; the build takes hours |
| Perception inference next to CARLA | Shares the GPU | — | A second GPU, or the Jetson in compute-in-the-loop, avoids contention |
| Compute-in-the-loop | A Jetson Orin; the Orin Nano Super is the cheapest entry | — | Needed from phase 5; plus a SocketCAN-supported USB-CAN adapter for CAN-in-the-loop |

### Current development machine

Fedora, RTX 3060 (12 GB), 16 GB RAM, Ryzen 5, Docker.

| Area | Verdict |
| --- | --- |
| Headless core, platform, CI | Enough |
| CARLA runtime | Below CARLA's recommended VRAM, but the FS scene (flat test area and cones) is far lighter than CARLA's towns; likely fine at reduced quality. Benchmark early |
| RAM | The main bottleneck; upgrade to 32 GB first |
| UE5 source build and editor | Fedora is not supported: use an Ubuntu 24.04 container (distrobox) or a dual-boot partition. With 16 GB RAM the build is likely to fail or crawl. Release packaging can run on a temporary 64 GB+ cloud VM, but iterative asset work needs a local editor, so 32–64 GB RAM is the lasting fix |
| Disk | See the storage budget |

### Storage budget

Figures are estimates except CARLA's stated requirement.

| Item | Size |
| --- | --- |
| CARLA UE5 package and Docker image | 130 GB (CARLA's stated requirement) |
| UE5 engine + CARLA source build, for asset work | About 250 GB (UE4-era builds already needed about 170 GB free) |
| Workbench and stack images (CUDA/TensorRT bases, several versions) | 50–100 GB |
| Recordings (MCAP with zstd, compressed images) | 300–500 GB to start |
| Synthetic datasets | 50–200 GB |
| **Total** | **1 TB NVMe minimum, 2 TB recommended** |

Raw sensor rates drive recording size: a 128-channel LiDAR at 10 Hz is about 1.5 M points/s, roughly 25 MB/s; one raw 1920×1200 RGB camera at 20 Hz is about 140 MB/s. Cameras are therefore recorded compressed, and MCAP chunks use zstd.

### Software and accounts

- Linux host with NVIDIA driver 550 or later (CARLA UE5 requirement), Docker, and the NVIDIA Container Toolkit with CDI. On Fedora: the RPM Fusion driver and SELinux labels on bind mounts (`:z`).
- Images: `osrf/ros` (Jazzy and Humble); a CARLA 1.0 image built from the release package, which ships its own Dockerfile.
- An Epic Games account linked to GitHub, for access to CARLA's Unreal Engine fork (source build only).
- Blender for the car and cone models (FBX export).
- A GitHub repository with Actions (amd64 and arm64 runners).
- Optional: a gamepad or steering wheel for manual driving.

### Testing without a team stack

1. Phases 1 and 2 need no stack: manual and auto-follow driving exercise the simulator, sensors, race control and recording.
2. The workbench ships a minimal reference stack: LiDAR cone clustering, an EKF on IMU, wheel speeds and GNSS, a centreline from cone midpoints, and pure pursuit with a PI speed controller. It closes the loop, runs in CI, and doubles as a template for teams.
3. Mock modes test the reference controller on its own.
4. Open-source FS stacks, such as FEUP's autonomous-systems (which already runs with PacSim), serve as third-party integration tests.

Sources: [CARLA UE5 quick start requirements](https://carla-ue5.readthedocs.io/en/latest/start_quickstart/) · [CARLA in Docker](https://carla-ue5.readthedocs.io/en/latest/build_docker/) · [Content authoring: props](https://carla-ue5.readthedocs.io/en/latest/content_authoring_props/) · [CARLA build FAQ](https://carla.readthedocs.io/en/latest/build_faq/)

## Implementation roadmap

Work starts with a frozen interface and a headless core that needs no CARLA; services, rendering and hardware come only when they have runs to serve. Phases 4 and 5 depend only on phase 1, so they can start in parallel if contributors are available.

See [Current Status & Next Steps](status-and-roadmap.md) for the live tracker of completed milestones, in-progress work, and explicitly deferred items.

```mermaid
flowchart LR
    P0["0 · Foundations (Done)"] --> P1["1 · Headless Core (Done)"]
    P1 --> P2["2 · Cameras & Assets (Deferred)"]
    P1 --> P3["3 · Car Runs & Platform (In Progress)"]
    P1 --> P4["4 · Gymnasium RL (In Progress)"]
    P1 --> P5["5 · Jetson & CAN (Deferred)"]
    P3 --> P6["6 · Community Benchmark (Future)"]
```

| Phase | Work packages | Exit gate |
| --- | --- | --- |
| 0 · Foundations | Interface spec v1 (`fsdw_msgs`, topic map, vehicle profile, run metadata, track and rules formats) reviewed with 1–2 partner teams; repository, CI on amd64 and arm64, Jazzy and Humble base images; CARLA benchmark on the dev machine; multi-arch image smoke test on a real Orin with JetPack 7.2; contact PacSim, ForzaETH (R-CARLA), Atlas Racing and eufs maintainers | Spec v1 tagged; benchmark numbers recorded |
| 1 · Headless core | Open-Car-Dynamics behind PacSim's `IVehicleModel`; orchestrator with step-synced and paced clocks and deadline logging; race control (missions, AS state machine, timing, penalties, FSG rules YAML first); IMU, wheel-speed and GNSS/INS models; body motion; mesh LiDAR ray-caster; manual and auto-follow driving; mock perception and mock state; recording profiles; `fsdw` CLI and static HTML report; reference stack; CI benchmark | Reference stack completes trackdrive in CI with identical results on two machines |
| 2 · Cameras and assets | FS car and cone models (Blender to UE5); test-area map and clutter set; CARLA camera bridge on the C++ client with post-processing and 6-DOF pose sync; mesh/CARLA scene consistency test; domain randomisation; dataset jobs with manifests and FSOCO-compatible export; fault injection | Labelled camera + LiDAR dataset exported; reference stack drives on rendered sensors |
| 3 · Car runs and platform | `fsdw upload` with pre-ingest audit; Postgres, object store and web UI with embedded Rerun viewer; twin tracks from layouts or team SLAM maps; log replay; open-loop dynamics check; SysID manoeuvre checklist and fitting script | First sim-vs-real report from a real test day |
| 4 · Gymnasium environment | pybind11 bindings to dynamics and race control; vectorised Gymnasium env without ROS 2; reward terms; policy packaging; MLflow link | A trained policy is benchmarked like any stack |
| 5 · Jetson and CAN | Real-time clock mode with PTP or chrony; network presets with DDS configs and compressed camera transport; ECU emulator framework (plugin API, DBC codec, bus timing, vcan and USB-CAN, reference ECU with sample DBC, CAN-log replay test); latency profiles for SIL | A Jetson runs the reference stack over Ethernet and CAN in real time, with timing scores recorded |
| 6 · Community benchmark | Public and hidden track suites; leaderboard; sandboxed container runs with quotas | Started only once at least two external teams use and help maintain the workbench |

**First steps**

- [ ] Run the CARLA tick benchmark on the dev machine and record the numbers (deferred until RAM/disk upgrade).
- [ ] Upgrade the dev machine to 32 GB RAM.
- [x] Draft `fsdw_msgs` v1 and the vehicle profile schema.
- [ ] Contact one or two partner FS teams to co-review the spec.
- [x] Create the repository skeleton with CI and base images.

## Risks and open questions

The biggest risks are rendering performance, proving realism, and keeping maintainers.

| Risk | Impact | Mitigation |
| --- | --- | --- |
| CARLA UE5 rendering is slow (0.10 peaked around 24–25 FPS) | Real-time compute-in-the-loop cannot keep up; long benchmark runs | Benchmark CARLA 1.0 early; LiDAR runs in the headless ray-caster, so CARLA renders cameras only; per-sensor `sensor_tick`; headless core for most work; mock perception in real-time mode |
| "Realistic" is unproven without real data | Teams distrust results | Validation dataset from a real FS car: skidpad and step-steer logs, LiDAR scans of cones, static GNSS log; publish the comparison |
| Two distros double the ROS-facing build and test matrix | More CI and maintenance; drift between distro builds | Only the simulator images and fsdw\_msgs are built for both, from one source and one CI matrix; Humble team images are team-maintained |
| Maintainers graduate (what stalled FSDS) | Project stalls | Maintainers from several teams; release process; collaborate with PacSim, Atlas Racing (HydrakonSim) and eufs |
| Licences | Redistribution blocked | Confirmed permissive: PacSim MIT, Open-Car-Dynamics Apache-2.0, Rerun MIT/Apache-2.0, CARLA code MIT and assets CC-BY; TTC tyre data never shipped |
| CARLA rendering is not bit-exact | Runs not perfectly reproducible | Seeded noise and full configs recorded; determinism promised for the headless core only |
| Running other teams' containers on a community instance | Security and cost | Sandboxing, network isolation, compute quotas |
| Team ECU emulations drift from the real ECU | CAN-in-the-loop results mislead | Emulators driven by the team's real DBC; CI replays a real CAN log against the emulator |
| Mesh LiDAR scene and CARLA scene diverge | Camera and LiDAR disagree | Both generated from the same track file and cone models; a consistency test in CI |
| Stacks that ignore the step barrier | Step-synced runs stall or log constant deadline misses | Reference stack and a small helper library implement the barrier; paced mode as the fallback |

**Open questions**

- [ ] Does CARLA 1.0's gyro read zero with physics off? (Irrelevant if the IMU always comes from dynamics, but affects CARLA's own sensor list.)
- [ ] Which FS teams will co-own the interface spec?
- [x] Bag viewer decided: Rerun (MIT / Apache-2.0, native MCAP support + self-hosted WASM web viewer). Verify live-streaming throughput over gRPC before adding live UI streaming.
- [ ] Exact LiDAR presets to ship first (most common FS sensors).
- [ ] Hosting and funding for a community benchmark instance.
