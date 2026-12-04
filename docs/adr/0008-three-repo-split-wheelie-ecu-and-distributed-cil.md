# ADR-0008: Three-Repository Split (`fsdw` + `fsdw_msgs` + `wheelie`), Team-Owned ECU Simulation, and Distributed CIL Topology

- **Status**: Accepted
- **Date**: 2026-12-04
- **Related**: [ADR-0001](0001-two-repo-split-and-dual-ros2-distros.md), [ADR-0002](0002-headless-cpp20-core-with-pluggable-dynamics.md), [ADR-0006](0006-in-process-gymnasium-rl-without-ros2.md), [cli/fsdw/ecu.py](../../cli/fsdw/ecu.py), [cli/fsdw/plugins.py](../../cli/fsdw/plugins.py), [docs/architecture.md](../architecture.md)

## Context

As Formula Student Driverless Workbench (**FSDW**) moved into Phase 2 (CARLA 1.0 UE 5.8 camera rendering) and Compute-in-the-Loop (CIL) testing across two machines:

1. **Empirical hardware benchmark (2026-12-04)**:
   - On the **Dell Precision 7760** (125 GiB RAM, i7-11850H, **RTX A3000 6 GB VRAM**), packaged CARLA 1.0 (UE 5.8) failed with Vulkan OOM (`3.3–4.0 GB` idle, spiking past `6 GB` the moment an RGB camera is spawned, even on `EmptyMap`).
   - On **`celebi`** (15 GiB RAM, **RTX 3060 12 GB VRAM**), packaged CARLA 1.0 passed cleanly at **24.4 FPS** on `Town10HD_Opt` (peak `8.6 GB` VRAM) and **34.4 FPS** on `EmptyMap` (`5.5–7.3 GB` VRAM, `5.5–6.0 GiB` host RAM still free).
2. **Team-specific autonomy, ECU, and RL code should not live inside the public workbench (`fsdw`)**:
   - Every Formula Student team has its own proprietary perception/SLAM/planning/control stack, its own custom ECU firmware/DBC/safety limits, and its own RL policy architectures & reward shaping.
   - However, the team's **ECU simulator** must connect to `fsdw`'s vehicle plant either in-process (same machine) or over the network (LAN), and the team's **RL trainer/policy** must execute directly on the simulator machine (`celebi`) in-process against `FsdwGymEnv` for fast iteration.

## Decision

1. **Adopt a Three-Repository Split**:
   - **`melihakay/fsdw_msgs`** *(public)*: Canonical ROS 2 message/service contract (`/fsdw/*`).
   - **`melihakay/fsdw`** *(public)*: Team-agnostic workbench — C++20 `_fsdw_core` dynamics/RaceControl/LiDAR, CARLA 1.0 sensor renderer bridge, `FsdwGymEnv`/`FsdwVecEnv`, MCAP/Rerun/Web UI/Platform, generic `EcuPlantLink` (`InProcessEcuPlantLink`, `TcpEcuPlantServer`/`TcpEcuPlantClient`, `UdpCanBus`, `SocketCanBus`, `DbcDatabase`), and generic `ControllerPlugin` loader (`--controller`, `--ecu`).
   - **`melihakay/wheelie`** *(private team repo)*: Team autonomy stack (`wheelie/stack`), team ECU simulator & DBC (`wheelie/ecu`, standalone `wheelie-ecu` daemon + `WheelieEcuPlugin`), and team RL agent (`wheelie/rl`, PPO+DAgger trainer importing `fsdw.gym_env`, `.npz` policy, and `fsdw --controller` plugin factory).

2. **Place `wheelie-ecu` on the Simulator Machine (`celebi`) in CIL — While Keeping Its Code in `wheelie`**:
   - On a real Formula Student car, the ECU lives on the **vehicle side of the physical CAN bus**, not inside the autonomy computer.
   - Running `wheelie-ecu` on `celebi` next to `fsdw` (connected via localhost `tcp://127.0.0.1:9700`) means:
     - `celebi` emulates the complete vehicle (plant + CARLA sensors + team ECU safety/watchdog/EBS/DBC).
     - `dell-otosan` emulates the pure autonomy computer (`wheelie-stack` + perception inference on 6 GB GPU, zero sim/ECU code).
     - The 1 Gbps Ethernet link (`192.168.1.20` ↔ `192.168.1.33`, 1 ms RTT) sits at the exact physical Autonomy↔Vehicle boundary, so swapping in a real physical ECU (`can0`) or moving to the real car requires zero stack changes.
   - Because `TcpEcuPlantServer` / `TcpEcuPlantClient` and `UdpCanBus` are network-transparent, teams may still deploy `wheelie-ecu` on the compute host or a third machine via `--ecu tcp://<host>:9700` when desired.

3. **Run `wheelie.rl` In-Process on the Simulator Machine (`celebi`) via `fsdw` Plugin Interfaces**:
   - `wheelie.rl` imports `fsdw.gym_env.FsdwGymEnv` directly for zero-ROS training throughput on `celebi`, and exposes a factory compatible with `fsdw run --controller wheelie.rl:make_controller` and `fsdw bench --controller ...` (optionally gated through `--ecu` as well).

4. **Assign Machine Roles by Empirical Hardware Strengths**:
   - **`celebi` (RTX 3060 12 GB VRAM, 15 GiB RAM — Sim & Platform PC)**: CARLA 1.0 sensor renderer, `fsdw` simulation core, `wheelie-ecu`, fast in-process `wheelie.rl` training/eval, **and all Workbench Platform services (Web UI `:8080`, Rerun WASM `:9090` / gRPC `:9876`, Postgres DB, SeaweedFS S3, and job worker)**.
   - **`dell-otosan` (125 GiB RAM, RTX A3000 6 GB VRAM — Autonomy Compute PC)**: Pure Compute-in-the-Loop **`wheelie-stack`** (camera/LiDAR perception inference on 6 GB GPU, SLAM, planning, control, CAN bridge), ROS 2 Jazzy dev builds, and zero simulator/platform services — matching the exact on-car compute boundary.

## Alternatives Considered

- **Keep team autonomy, ECU, and RL inside `fsdw`**: Rejected; blurs workbench vs. team IP, prevents making team code private, and encourages accidental coupling to simulator internals.
- **Run `wheelie-ecu` on the Dell autonomy machine during CIL**: Works over `--ecu tcp://192.168.1.33:9700`, and our protocol supports it, but putting ECU on the autonomy computer blurs the real-world Vehicle↔Compute boundary and adds unnecessary network RTT to the inner Plant↔ECU loop.
- **Run CARLA 1.0 on the Dell (6 GB VRAM)**: Empirically disproven — UE 5.8 OOMs as soon as an RGB camera is spawned (requires ~7.5–8.6 GB VRAM).

## Consequences

- **Positive**: Clean public/private separation (`fsdw` stays reusable by any FS team; `wheelie` stays private); zero-code-change transition from SIL → CIL → HIL → Real Car; maximum RL iteration speed on `celebi`; CARLA 1.0 runs comfortably above real-time (24–34 FPS) on existing hardware.
- **Trade-off**: Two-machine CIL requires direct LAN routing between `celebi` (`192.168.1.20`) and `dell-otosan` (`192.168.1.33`) bypassing corporate VPN `192.168.0.0/16` capture, plus matching `fsdw_msgs` versions on both machines.
