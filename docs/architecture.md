# FSD Workbench — System Architecture & Diagrams

This document provides visual system architecture diagrams (in Mermaid) illustrating how **FSD Workbench** connects its headless C++20 simulation core, ROS 2 `/fsdw` interface, MCAP + Rerun visualization pipeline, Sim-vs-Real comparison engine, RL environment, and self-hosted platform services.

For rationale behind these choices, see the [Architecture Decision Records](adr/README.md). For full narrative specifications, see [System Design](system-design.md).

---

## 1. High-Level System Architecture (Four Layers)

FSD Workbench separates the platform, the simulation core, the canonical ROS 2 `/fsdw` interface, and the team autonomy stack so that the exact same stack image runs in simulation, compute-in-the-loop, or on the real vehicle.

```mermaid
flowchart TB
    subgraph Platform["Layer 1: Platform & Developer Interface"]
        CLI["fsdw CLI (run / bench / eval / upload / track / simreal / rl / ui)"]
        WebUI["Web UI (:8080) & API"]
        RerunWeb["Self-Hosted Rerun WASM Viewer (:9090) & gRPC Proxy (:9876)"]
        Worker["Background Job Worker"]
        PG[("Postgres 16 (Runs, Metrics, Benchmarks, Jobs)")]
        S3[("SeaweedFS S3 / Local ./runs (MCAP & Artifacts)")]
    end

    subgraph SimCore["Layer 2: Headless C++20 Simulation Core (fsdw_core)"]
        Orch["Orchestrator (Step-Synced / Paced Clock & Delay Buffer)"]
        Dyn["IVehicleModel (Chrono::Vehicle / Open-Car-Dynamics / single-track-mf)"]
        Race["Race Control (FSG / FS-AI Rules, Timing, AS State Machine)"]
        Sensors["Inertial & GNSS Sensor Models (1 kHz IMU, Wheel Speeds, GNSS)"]
        Lidar["Headless 3D LiDAR Ray-Caster (6-DOF Pose, Cone Frustums)"]
        Faults["Fault Injection & Track Clutter"]
        Carla["Optional: CARLA UE5 Camera Bridge (Physics Off, Deferred)"]
    end

    subgraph Interface["Layer 3: Canonical Interface (fsdw_msgs — Jazzy / Humble)"]
        Topics["/fsdw/* Topics (Sensors, Vehicle State, Perception, Planning, Control, Ground Truth)"]
        MCAP["Canonical MCAP Archive (Official mcap + zstd Chunks)"]
    end

    subgraph Consumers["Layer 4: Autonomy Stack & Real Vehicle"]
        RefStack["Reference Stack (Raw LiDAR Clustering + EKF + Pure Pursuit)"]
        TeamStack["Team Autonomy Stack Container (SIL / Compute-in-the-Loop)"]
        RLPolicy["Trained RL Policy (FsdwGymEnv / PPO Packaged Controller)"]
        RealCar["Real Formula Student Vehicle (Remapped to /fsdw/*)"]
    end

    CLI --> Orch
    CLI --> WebUI
    WebUI --> PG
    WebUI --> S3
    WebUI --> RerunWeb
    Worker --> PG
    Worker --> S3
    Worker --> Orch

    Orch --> Dyn
    Orch --> Race
    Orch --> Sensors
    Orch --> Lidar
    Orch --> Faults
    Orch -. "Optional 6-DOF pose" .-> Carla

    SimCore -->|"fsdw_sim_node / headless runner"| Topics
    SimCore -. "Live gRPC (--live-rerun)" .-> RerunWeb
    Topics <--> RefStack
    Topics <--> TeamStack
    Topics <--> RLPolicy

    Topics --> MCAP
    RealCar -->|"fsdw upload (Pre-Ingest Audit)"| MCAP
    MCAP --> S3
```

---

## 2. Deterministic Step-Synced Simulation Loop

In step-synced mode (used by CI, benchmarks, and RL), the orchestrator owns virtual time and steps dynamics at 1 kHz so identical seeds produce identical results across machines.

```mermaid
sequenceDiagram
    participant Orch as Orchestrator
    participant Stack as Autonomy Stack / Auto-Follow / RL Policy
    participant Dyn as IVehicleModel (Chrono / OCD / single-track-mf)
    participant Sens as 3D LiDAR & Inertial/GNSS
    participant RC as Race Control
    participant Rec as MCAP Writer & Live Rerun

    loop Control Step (e.g. 50 Hz, virtual time t)
        Orch->>Sens: Sample IMU, Wheel Speeds, GNSS, 3D LiDAR at 6-DOF pose
        Orch->>Stack: Publish sensors & state stamped at t
        Stack-->>Orch: ControlCommand (steering, accel/torque) within compute_budget
        alt Stack misses compute_budget deadline
            Orch->>Orch: Hold last command & log deadline miss
        end
        Orch->>Orch: Apply compute + actuation delay buffer

        loop Substeps (20x at 1 kHz, dt = 0.001 s)
            Orch->>Dyn: step(delayed_cmd, 0.001)
            Dyn-->>Orch: Updated 6-DOF pose, velocities, wheel states
            Orch->>RC: update(state, 0.001) — timing lines, cone hits, off-course
        end

        Orch->>Rec: Write MCAP frames (and stream gRPC if --live-rerun)
        Orch->>Orch: Advance sim clock (t += dt_ctrl)
    end
```

---

## 3. Autonomous System (AS) & Race Control State Machine

Race control enforces FSG / FS-AI competition rules directly from ground-truth dynamics (never from renderer state).

```mermaid
stateDiagram-v2
    [*] --> AS_OFF
    AS_OFF --> AS_READY : "Mission selected & checks passed"
    AS_READY --> AS_DRIVING : "GO signal received (after stand-still delay)"
    AS_DRIVING --> AS_FINISHED : "Target laps / distance complete & car stopped"
    AS_DRIVING --> AS_EMERGENCY : "RES trigger / EBS activation / Watchdog fault"
    AS_READY --> AS_EMERGENCY : "EBS / safety fault"
    AS_DRIVING --> DNF_TIMEOUT : "DNF timeout or excessive off-course violations"
    AS_FINISHED --> [*]
    AS_EMERGENCY --> [*]
    DNF_TIMEOUT --> [*]
```

---

## 4. Recording, Click-to-Load Lazy Visualization & Live Streaming Pipeline

`run.mcap` (official zstd-compressed MCAP) remains the single canonical source of truth. On `/runs/{id}/view`, the embedded Rerun viewer stays unloaded until the user clicks **Load Visualization**, avoiding automatic WASM/conversion work when only inspecting metrics. Once loaded, `default_fsdw_blueprint()` provides switchable **3D Vehicle (Follow)** (`origin="/world/vehicle"`) and **3D World (Fixed)** (`origin="/world"`) camera tabs alongside speed, lateral, wheel-speed, and race-event panels.

```mermaid
flowchart LR
    subgraph Sources["Run Producers"]
        Headless["Headless Runner (fsdw run / fsdw bench)"]
        ROS2["ROS 2 Bridge (fsdw_sim_node + stack)"]
        Car["Real Vehicle (fsdw upload + audit)"]
    end

    subgraph Storage["Run Directory / Object Store"]
        MCAP["run.mcap (Canonical zstd MCAP)"]
        Meta["metadata.json & metrics.json"]
        Track["track.yaml (or twin_track.yaml)"]
        RRDCache["run.rrd (Lazy Cached Rerun Export)"]
    end

    subgraph Services["Visualization & Analysis"]
        Web["fsdw.web (:8080) — /runs/{id}/view (Click-to-Load)"]
        Logger["RerunRunLogger (3D Vehicle Follow + World Fixed Tabs, LiDAR, TP/FP/FN, Path, Wheels)"]
        RerunHTTP["Rerun WASM Web Viewer (:9090)"]
        RerunGRPC["Rerun gRPC Proxy (:9876)"]
        Desktop["Desktop Tools (Lichtblick / Foxglove / ros2 bag)"]
    end

    subgraph Clients["Users (Desktop / Tablet LAN)"]
        Browser["Web Browser / iPadOS Safari"]
    end

    Headless --> MCAP
    Headless --> Meta
    Headless --> Track
    ROS2 --> MCAP
    Car --> MCAP

    Headless -. "--live-rerun" .-> Logger
    Logger -. "gRPC Stream" .-> RerunGRPC
    RerunGRPC --> RerunHTTP

    Web -->|"On Load Visualization click: GET /runs/{id}/run.rrd (206 Range + CORS)"| RRDCache
    MCAP -->|"Lazy convert if missing or stale (GT or Estimation Odom)"| Logger
    Logger --> RRDCache

    Browser -->|"Inspect metrics, compare, sim-vs-real"| Web
    Browser -->|"Click Load Visualization (embedded iframe) or /live"| RerunHTTP
    MCAP --> Desktop
```

---

## 5. Sim-vs-Real Comparison & System Identification Pipeline

Real vehicle recordings are audited, matched to a digital twin track (from a known layout or from the car's SLAM cone map), and evaluated via both closed-loop twin simulation and open-loop dynamics replay.

```mermaid
flowchart LR
    CarBag["Real Vehicle MCAP"] --> Audit["Pre-Ingest Audit (fsdw upload)"]
    Audit --> TwinBuild{"Twin Track Source"}

    TwinBuild -->|"Known layout"| Layout["Track Layout YAML"]
    TwinBuild -->|"Unknown layout"| SLAM["Extract /fsdw/mapping/cones (Flag circularity warning)"]

    Layout --> TwinTrack["twin_track.yaml"]
    SLAM --> TwinTrack

    TwinTrack --> ClosedLoop["Closed-Loop Twin Sim (Same Stack Version)"]
    CarBag --> OpenLoop["Open-Loop Replay (Feed Real Controls into Dynamics)"]
    CarBag --> SysID["SysID Fitting (Step-Steer / Skidpad Parameter Fit)"]

    ClosedLoop --> Compare["Sim-vs-Real Comparator (simreal.json)"]
    OpenLoop --> Compare
    CarBag --> Compare

    Compare --> Metrics["Stack Deltas, Lateral Deviation, Speed RMSE, KS & 1-Wasserstein Shift Stats"]
    Metrics --> UI["Web UI: /simreal & /simreal/{id}"]
```

---

## 6. In-Process RL Training & Benchmark Parity Loop

Reinforcement learning bypasses ROS 2 IPC via direct `pybind11` bindings into `_fsdw_core`, then evaluates trained policies through the exact same `fsdw bench` harness used for classical stacks.

```mermaid
flowchart LR
    TrackGen["Procedural FSG Track Generator (trackgen.py)"] --> Env["FsdwGymEnv (In-Process C++20 _fsdw_core, 52-dim cone_map)"]
    Env --> Feat["31-dim Permutation-Invariant Cone Corridor Features"]
    Feat -->|"DAgger Recovery Warm-Start + PPO"| PPO["Stable-Baselines3 PPO (CPU PyTorch [64,64] MLP)"]
    PPO --> Model["Portable Policy (.zip + Zero-PyTorch .npz + .json)"]
    Model --> Wrapper["make_policy_controller (fsdw run / fsdw rl bench)"]
    Wrapper --> Bench["Standard Benchmark Suite (Acceleration, Skidpad, Trackdrive)"]
    Bench --> CompareView["Web UI /compare (fsdw-rl-ppo vs fsdw-auto-follow)"]
```

---

## 7. Self-Hosted Platform Topology & Data Model

### Deployment Topology (`deploy/compose.yaml`)

```mermaid
flowchart TB
    User["Team Browser / Tablet / CLI"] -->|":8080 HTTP"| Web["web container (fsdw.web, mem: 2g)"]
    User -->|":9090 WASM UI"| Web
    User -->|":9876 gRPC"| Web

    Web -->|"SQL (psycopg)"| DB[("db container: Postgres 16 (mem: 512m)")]
    Web -->|"S3 API (boto3)"| S3[("objectstore container: SeaweedFS S3 (mem: 512m)")]

    Worker["worker container (fsdw platform worker, mem: 2g)"] -->|"FOR UPDATE SKIP LOCKED"| DB
    Worker -->|"Upload run.mcap / artifacts"| S3
    Worker -->|"Execute fsdw run / bench / simreal"| Sim["Headless fsdw_core"]
```

### Core Platform Entities

```mermaid
erDiagram
    STACK_VERSION ||--o{ RUN : "produces"
    STACK_VERSION ||--o{ BENCHMARK_RESULT : "scored_in"
    TRACK ||--o{ RUN : "executed_on"
    RUN ||--o{ ARTIFACT : "stores"
    RUN ||--o| SIMREAL_REPORT : "vehicle_run"
    RUN ||--o| SIMREAL_REPORT : "twin_run"
    JOB ||--o| RUN : "creates"

    STACK_VERSION {
        string name
        string git_sha
        string image_digest
        timestamp created_at
    }

    TRACK {
        string track_id
        string discipline
        string source
        jsonb metadata
    }

    RUN {
        string run_id PK
        string run_type
        string discipline
        string status
        jsonb metrics
        timestamp created_at
    }

    ARTIFACT {
        string sha256 PK
        string run_id FK
        string kind
        string s3_key
        bigint size_bytes
    }

    BENCHMARK_RESULT {
        string suite_id PK
        string stack_name
        string git_sha
        jsonb summary
        timestamp created_at
    }

    SIMREAL_REPORT {
        string report_id PK
        string vehicle_run_id FK
        string twin_run_id FK
        string twin_source
        jsonb report_json
    }

    JOB {
        uuid job_id PK
        string kind
        string status
        jsonb payload
        timestamp created_at
    }
```

---

## 9. Three-Repository Split & Multi-Machine Deployment Scenarios ("What Works Where")

FSD Workbench uses a **three-repository architecture** so team-proprietary autonomy, ECU firmware/DBC, and RL policies live in a private team repo (`wheelie`) while depending cleanly on `fsdw_msgs` (ROS 2 contract) and `fsdw` (simulator, CARLA renderer, Gymnasium environment, plugin hooks, and scoring):

```mermaid
flowchart LR
    subgraph PublicContract["melihakay/fsdw_msgs (Public)"]
        Msgs["ROS 2 /fsdw/* Messages & Services (Jazzy / Humble)"]
    end

    subgraph PublicWorkbench["melihakay/fsdw (Public Workbench)"]
        Core["C++20 _fsdw_core (OCD RWD+LSD, RaceControl, 3D LiDAR)"]
        CarlaBridge["CARLA 1.0 UE 5.8 Camera Renderer Bridge"]
        Gym["FsdwGymEnv / FsdwVecEnv"]
        EcuAPI["ECU & Controller Abstractions (EcuPlantLink, TcpEcuPlant, UdpCanBus, ControllerPlugin)"]
        EvalUI["MCAP Recorder, Metrics, Rerun 3D, Web UI, Platform"]
    end

    subgraph PrivateTeam["melihakay/wheelie (Private Team Repo)"]
        Stack["wheelie/stack (ROS 2 Perception, SLAM, Planning, Control)"]
        TeamEcu["wheelie/ecu (WheelieEcuPlugin, Team DBC, wheelie-ecu Daemon)"]
        TeamRL["wheelie/rl (Cone Features, PPO+DAgger Trainer, .npz Policy, Plugin Factory)"]
    end

    PublicWorkbench -->|"publishes / subscribes"| PublicContract
    Stack -->|"ROS 2 /fsdw/* & CAN"| PublicContract
    TeamEcu -->|"implements EcuEmulatorPlugin / TcpEcuPlantServer"| EcuAPI
    TeamRL -->|"trains on FsdwGymEnv & plugs into --controller"| Gym
    TeamRL -->|"benchmarks via fsdw run/bench"| EcuAPI
```

### Deployment Matrix by Scenario

> **Platform Services Rule:** All workbench services (**Web UI `:8080`**, **Rerun WASM `:9090` + gRPC `:9876`**, **Postgres 16 DB**, **SeaweedFS S3**, and **background worker**) always run on the **Sim PC (`celebi`)** — never on the autonomy compute PC (`dell-otosan`), keeping the compute PC strictly dedicated to the autonomy stack.

| Scenario | Simulator & Platform PC (`celebi`: RTX 3060 12 GB, 15 GiB RAM) | Autonomy Compute PC (`dell-otosan`: 125 GiB RAM, RTX A3000 6 GB) | Transport & Interfaces |
| --- | --- | --- | --- |
| **A. Fast RL Training & Eval** | `fsdw` (`_fsdw_core` + `FsdwGymEnv`) + `wheelie.rl` trainer & `fsdw bench --controller wheelie.rl:make_controller` (headless, in-process, optional `--ecu`) + **UI / Rerun / DB / S3** | Idle / unused (or offline stack development) | In-process Python/pybind11 (zero ROS 2 overhead) |
| **B. Single-Machine SIL / CI** | `fsdw_sim_node` (or `fsdw run`) + `wheelie-ecu` (in-process or `tcp://127.0.0.1:9700`) + `wheelie-stack` + **UI / Rerun / DB / S3** | Not required (or headless CI runs independently) | In-process / localhost TCP (`:9700`) / `vcan0` / local DDS |
| **C. Distributed CIL + CARLA 1.0** | **Vehicle & Platform Side:** `fsdw_sim_node` + **CARLA 1.0 (UE 5.8)** renderer + **`wheelie-ecu`** (`tcp://127.0.0.1:9700`) + MCAP recorder + **UI / Rerun / DB / S3** | **Autonomy Side Only:** **`wheelie-stack`** (camera/LiDAR perception on 6 GB GPU, SLAM, planner, controller, CAN/ROS bridge) | 1 Gbps Ethernet (`192.168.1.20` ↔ `192.168.1.33`, 1 ms RTT): ROS 2 DDS (sensors/images/LiDAR) + **UDP-CAN (`UdpCanBus`) / ECU topics** (`0x500`–`0x510`) |
| **D. Physical-ECU HIL** | `fsdw_sim_node` + **CARLA 1.0** + `SocketCanBus(can0)` plant bridge + **UI / Rerun / DB / S3** | `wheelie-stack` (or Jetson) on physical `can0`; **Real Hardware ECU** sits on the CAN bus between them | Physical CAN bus (`can0`) + Gigabit Ethernet (sensors) |
| **E. Real Vehicle** | Offline post-processing, Sim-vs-Real digital twin, and **UI / Rerun / DB / S3** | On-car compute (Jetson / Dell) runs `wheelie-stack` → real `can0` → **Real ECU & Car**; uploads `run.mcap` via `fsdw upload` to `celebi` | Physical CAN + real sensors |

### Scenario C: Distributed Compute-in-the-Loop (CIL) Topology

In CIL, **`wheelie-ecu` and all Platform services (Web UI, Rerun, Postgres DB, SeaweedFS S3) run on `celebi` (the simulator PC)**, even though `wheelie-ecu`'s source code lives in `wheelie`. This places the Gigabit Ethernet link at the exact physical boundary between the **Autonomy Computer** and the **Vehicle** (so `dell-otosan` runs only the unmodified competition stack):

```mermaid
flowchart LR
    subgraph Celebi["celebi — Sim, Vehicle & Platform PC (192.168.1.20 · RTX 3060 12 GB · 15 GiB RAM)"]
        Core["fsdw_sim_node / _fsdw_core (1 kHz OCD RWD+LSD, RaceControl, LiDAR)"]
        Carla["CARLA 1.0 (UE 5.8, Physics Off · 24–34 FPS @ 720p)"]
        ECU["wheelie-ecu Daemon (from wheelie repo · DBC, AS State, Watchdog, EBS)"]
        Platform["Workbench Services (Web UI :8080, Rerun :9090/:9876, Postgres DB, SeaweedFS S3, MCAP)"]
        Core -->|"6-DOF pose (RPC :2000)"| Carla
        Core <-->|"PlantState / PlantActuatorCommand (tcp://127.0.0.1:9700)"| ECU
        Core -->|"run.mcap & live gRPC"| Platform
    end

    subgraph Dell["dell-otosan — Pure Autonomy Compute PC (192.168.1.33 · 125 GiB RAM · RTX A3000 6 GB)"]
        Perc["wheelie Perception (Camera + LiDAR Inference on 6 GB GPU)"]
        Plan["wheelie SLAM, Path Planner & Controller"]
        CanBr["wheelie CAN / ROS Bridge"]
        Perc --> Plan --> CanBr
    end

    Carla -->|"Camera RGB / Depth (1 Gbps LAN · ROS 2 DDS)"| Perc
    Core -->|"3D LiDAR, IMU, GNSS (1 Gbps LAN · ROS 2 DDS)"| Perc
    ECU <-->|"FSG CAN 0x500-0x510 (1 Gbps LAN · UdpCanBus / ROS)"| CanBr
```

> **Optional remote ECU deployment:** Because `TcpEcuPlantClient` connects to any `tcp://host:port` endpoint, a team can also run `wheelie-ecu` on `dell-otosan` (`--ecu tcp://192.168.1.33:9700`) or a third host without changing `fsdw`.

### Scenario A: Fast RL Iteration Loop (All In-Process on `celebi`)

```mermaid
flowchart LR
    subgraph CelebiRL["celebi — High-Throughput In-Process RL Loop (Zero ROS 2)"]
        GymEnv["fsdw.gym_env.FsdwGymEnv (C++20 _fsdw_core + Procedural Tracks)"]
        Trainer["wheelie.rl PPO + DAgger Trainer"]
        Export["Portable .npz / .zip Policy"]
        Bench["fsdw bench --controller wheelie.rl:make_controller (--ecu optional)"]
        GymEnv <-->|"step() / obs / reward"| Trainer
        Trainer --> Export --> Bench
    end
```
