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
        Dyn["IVehicleModel (Open-Car-Dynamics RWD+LSD / single-track-mf)"]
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
    participant Dyn as IVehicleModel (OCD / single-track-mf)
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
