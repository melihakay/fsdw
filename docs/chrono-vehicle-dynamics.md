# Project Chrono (`chrono-vehicle`) Multi-Body Dynamics Backend

FSD Workbench includes a deterministic, headless **Project Chrono 9.0.1 (`Chrono::Vehicle`)** multi-body vehicle dynamics backend behind `IVehicleModel` ([vehicle_model.hpp](../core/include/fsdw_core/vehicle_model.hpp)), selectable anywhere via `--dynamics chrono-vehicle` (or `dynamics.backend: chrono-vehicle` in a vehicle profile).

## 1. Modeled Subsystems

Implemented programmatically in [core/src/chrono_vehicle_model.cpp](../core/src/chrono_vehicle_model.cpp) and parameterized directly from `VehicleParams` (zero external runtime data-path dependencies):

- **Chassis (`FsChassis` / `ChRigidChassis`)**: 6-DOF sprung monocoque rigid body with rear-axle reference origin, parameterized mass/CoG/inertia, and aerodynamic drag + downforce (`FsAeroForce` via `ChChassis::ExternalForceTorque`), which compresses the suspension at speed.
- **Front & Rear Suspension (`FsDoubleWishbone` / `ChDoubleWishbone`)**: 3D multi-body upper/lower A-arms, upright, spindle, tie-rod, static camber (`-1.4°` front / `-1.0°` rear), direct-acting coilover spring + damper with bump/rebound stops and static equilibrium preload.
- **Anti-Roll Bars (`FsAntirollBar` / `ChAntirollBarRSD`)**: Physical torsion-bar anti-roll bars on both front (`160 N·m/rad`) and rear (`110 N·m/rad`) axles.
- **Steering (`FsRackPinion` / `ChRackPinion`)**: Physical rack-and-pinion linkage calibrated to `VehicleParams::max_steering_angle_rad`, driven through a PT1 rate-limited steering actuator (`tau = 0.03 s`).
- **Powertrain & Driveline**: Single-speed electric motor (`FsElectricEngine` + `FsSingleSpeedTransmission`, `3.5:1` reduction, instant torque from 0 RPM) coupled to a RWD Torsen limited-slip differential (`FsDrivelineRwdLsd`, `2.5:1` max bias) and `70/30` front-biased hydraulic brakes (`FsBrake`) with friction-scaled RWD traction control and 4-wheel ABS modulation.
- **Tires (`FsTMeasyTire` / `ChTMeasyTire`)**: Formula Student `16×7.5-10` slick tire curves with combined longitudinal/lateral slip, vertical load sensitivity (`pn` vs `2*pn`), pneumatic trail self-aligning torque, and wet-road friction scaling driven by `VehicleParams::pacejka_d` on `FlatTerrain`.
- **Determinism**: Built with `ENABLE_OPENMP=OFF` and `ENABLE_TBB=OFF` and solved with `ChSolver::Type::BARZILAIBORWEIN` (`120` iterations) at `dt <= 0.001 s`, yielding **bit-exact determinism** across identical runs.

## 2. Building with Project Chrono

Fetch and build the minimal headless Chrono 9.0.1 libraries (`libChronoEngine.so` + `libChronoEngine_vehicle.so`, ~28 MB installed, no Irrlicht/VSG/models/demos):

```bash
third_party/fetch_chrono.sh --build
cmake -S core -B core/build -DCMAKE_BUILD_TYPE=Release -DFSDW_ENABLE_CHRONO=AUTO
cmake --build core/build -j4
ctest --test-dir core/build --output-on-failure
```

> [!TIP]
> On RAM-constrained hosts (< 16 GiB RAM), either cap parallelism (`CHRONO_BUILD_JOBS=2`) or build Chrono on a high-RAM machine with portable `-DUSE_SIMD=OFF -DCMAKE_CXX_FLAGS=-march=x86-64-v3` and copy `third_party/chrono/install/`.

## 3. Usage

```bash
# Headless run
python3 -m fsdw.cli run --track tracks/fsg_trackdrive_max_500m.yaml \
  --rules spec/examples/rules_fsg_2026.yaml \
  --profile spec/examples/vehicle_profile.yaml \
  --dynamics chrono-vehicle

# CARLA stereo camera + Chrono multi-body physics (lockstep)
python3 -m fsdw.cli carla run --track tracks/fsg_trackdrive_max_500m.yaml \
  --dynamics chrono-vehicle --weather ClearNoon --full-lap
```

## 4. Measured Benchmarks (497 m Hockenheimring Trackdrive)

Measured headless on `celebi` (AMD Ryzen 5 3600X, single-threaded, 20 Hz control / 1 kHz dynamics substeps, `AutoFollow`, 1 lap):

| Backend | Road Grip (`mu`) | Status | Lap Time | Cones Hit | Peak Speed | Peak `ay` | Peak Roll | Peak Pitch | Wall Time / Tick | Realtime Factor |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `single-track-mf` | Dry (`1.35`) | `FINISHED` | 40.94 s | 0 | 13.20 m/s | 8.20 m/s² | 1.15° | 0.68° | 1.70 ms | 29.3× RT |
| `open-car-dynamics` | Dry (`1.35`) | `FINISHED` | 41.42 s | 0 | 13.20 m/s | 9.29 m/s² | 0.00° | 0.00° | 1.96 ms | 25.5× RT |
| `chrono-vehicle` | Dry (`1.35`) | `FINISHED` | **40.55 s** | **0** | 13.50 m/s | 10.10 m/s² | **0.83°** | **0.65°** | 30.77 ms | **1.6× RT** |
| `chrono-vehicle` | Light Rain (`0.92`) | `FINISHED` | **43.21 s** | **0** | 13.50 m/s | 8.07 m/s² | **0.67°** | **0.68°** | 30.14 ms | **1.7× RT** |
| `chrono-vehicle` | Heavy Rain (`0.65`) | `FINISHED` | **48.46 s** | **0** | 13.50 m/s | 6.44 m/s² | **0.53°** | **0.46°** | 30.61 ms | **1.6× RT** |

**When to choose which backend:**
- **`single-track-mf`** (~29× RT): Fast RL training, hyperparameter sweeps, quick smoke CI.
- **`open-car-dynamics`** (~25× RT): Fast double-track validation, large batch benchmarks.
- **`chrono-vehicle`** (~1.6× RT): High-fidelity 3D multi-body suspension/ARB/camber/load-transfer/combined-slip tire validation and realistic pitch/roll camera horizon motion in CARLA lockstep runs.
