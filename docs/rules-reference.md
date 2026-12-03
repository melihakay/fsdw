# Formula Student Driverless Rules Reference

Distilled regulatory constraints from **Formula Student Germany (FSG) Rules 2026/2027** (Driverless Cup `[DC ONLY]` & Driverless Specification) and **Formula Student UK / FS-AI** that directly govern FS Workbench's Race Control, Track/Asset generation, Evaluation, and ECU/CAN emulation.

> Always cross-check numeric values against the official competition handbook PDF published for the target season (`formulastudent.de/pr/rules-documents/` and the IMechE FSUK Rules Hub).

---

## 1. Cones & Track Geometry (FSG Driverless Specification)

| Property | Small Cones (Blue / Yellow / Orange) | Large Cones (Big Orange) |
| --- | --- | --- |
| Base footprint (square) | `228 mm × 228 mm` | `285 mm × 285 mm` |
| Height | `325 mm` | `505 mm` |
| Approximate mass | `0.45 kg` | `1.05 kg` |
| Role | Blue = left border, Yellow = right border, Orange = entry/exit lanes | Start, finish, and timekeeping gates (placed before & after lines) |

- **Cone spacing:** Maximum **5.0 m** in the driving direction; tighter in corners.
- **Track width:** Minimum **3.0 m** (3.0–3.5 m typical for Autocross / Trackdrive; **3.00 m** exact path width on Skidpad).
- **Skidpad (`D 4.1`):** Twin figure-eight circles — inner circle diameter **15.25 m**, outer circle diameter **21.25 m**, center-to-center distance **18.25 m**, driving path width **3.00 m**.
- **Acceleration (`D 5.1`):** Straight **75 m** timed section; vehicle staged behind start line (foremost part `0.30 m` behind timing line in standard staging), followed by a straight braking / stop zone.
- **Trackdrive (`D 8.1`):** **10 laps** around a **200 m–500 m** closed circuit (~2–5 km total).
- **Painted track limit lines:** Present on **Skidpad** and **Trackdrive** (yellow, green, or white chalk spray); **not present** on **Acceleration** or **EBS Test** (relevant to Phase 2 CARLA rendering & clutter).

---

## 2. Dynamic Event Rules, Penalties & Scoring (`D 4`–`D 10`)

### Operational constraints for Race Control & Benchmark Runner
- **No external "last lap" signal:** In Trackdrive the vehicle must count its own laps, cross the finish line after lap 10, come to a safe stop inside the stop zone (typically `30 m`), and transition itself to `AS_FINISHED`.
- **No prior-run map reuse:** Multiple runs on the same track must not reuse stored maps or trajectory data from previous runs (the benchmark runner starts each run in a clean container state).
- **Cones stay displaced:** Knocked cones are **not** reset mid-run (both the LiDAR mesh and CARLA scene topple hit cones for the remainder of the run).

### Penalty definitions (`D 9` / `D 10`)
- **DOO (Down or Out):** A cone is knocked over **or** its entire square base lies outside its marked box.
  - FSG Skidpad: **`+0.2 s`** per cone.
  - FSG Acceleration, Autocross, Trackdrive (and FS-AI Trackdrive): **`+2.0 s`** per cone.
- **OC (Off-Course):** **All four wheels** leave the defined track boundaries (or a gate/slalom is missed).
  - FSG Acceleration & Skidpad: **DQ / DNF** for that run.
  - FSG Autocross & Trackdrive (and FS-AI Trackdrive): **`+10.0 s`** per occurrence.
- **USS (Unsafe Stop / AS state failure):** Failure to stop inside the post-finish zone or enter `AS_FINISHED` cleanly results in **DQ** at FSG (or `-50 pts` / DQ under FS-AI rules).

### Scoring formulas (`D 9.1.1` & `D 9.3.2`)

Corrected run time: $T_{\text{team}} = T_{\text{raw}} + \sum \text{Penalties}$ (capped at $T_{\max}$).

- **Default parabolic formula (`D 9.1.1`)** — FSG Acceleration, Skidpad, Trackdrive:
  $$\text{Score} = (P_{\max} - P_{\min}) \cdot \left(\frac{T_{\max} - T_{\text{team}}}{T_{\max} - T_{\min}}\right)^2 + P_{\min}$$
- **Autocross DC linear formula (`D 9.3.2`)**:
  $$\text{Score} = 0.9\,P_{\max} \cdot \left(\frac{T_{\max} - T_{\text{team,total}}}{T_{\max} - T_{\min}}\right) + 0.1\,P_{\max}, \quad T_{\text{team,total}} = \min\!\left(T_1, \frac{T_1 + T_2}{2}\right)$$

| Discipline (FSG DC) | Formula | $P_{\max}$ | $P_{\min} / P_{\max}$ | $T_{\max} / T_{\min}$ | DOO penalty | OC penalty |
| --- | --- | --- | --- | --- | --- | --- |
| Acceleration | Quadratic (`D 9.1.1`) | 75 | 0.05 | 2.25 | +2.0 s | DQ |
| Skidpad | Quadratic (`D 9.1.1`) | 75 | 0.05 | 1.70 | +0.2 s | DQ |
| Autocross | Linear (`D 9.3.2`) | 100 | 0.10 | 1.40 | +2.0 s | +10.0 s |
| Trackdrive | Quadratic (`D 9.1.1`) | 200 | 0.10 | 1.50 | +2.0 s | +10.0 s |

*FS-AI Trackdrive variant:* Uses $T_{\max} = 2.0 \times T_{\min}$, awards per-lap completion bonuses (e.g. +10 pts/lap), and applies a 50-point penalty or DQ on unsafe stop.

---

## 3. Autonomous System States, ASSI & Safety (`T 14`, `T 15`)

| State (`VehicleState.as_state`) | ASSI Pattern | Meaning |
| --- | --- | --- |
| `AS_OFF` (`1`) | Off | ASMS off; manual or powered-down state |
| `AS_READY` (`2`) | Yellow continuous | All self-checks passed, EBS armed, waiting for RES Go |
| `AS_DRIVING` (`3`) | Yellow flashing | Autonomous mission active |
| `AS_EMERGENCY` (`4`) | Blue flashing (+ intermittent sound) | Fault or RES/EBS triggered; SDC open, brakes clamped |
| `AS_FINISHED` (`5`) | Blue continuous | Mission complete and vehicle at safe standstill |

### Mandatory Timing & Safety Rules
- **AS Ready dwell (`T 14.9`):** The vehicle MUST remain in `AS_READY` for at least **5.0 seconds** before the RES "Go" signal can engage `AS_DRIVING` (R2D).
- **EBS reaction time (`T 15`):** Time from opening the Shutdown Circuit (SDC) to start of deceleration MUST be **≤ 200 ms**.
- **EBS release:** Once activated, EBS stays clamped until manual reset via deactivation points (`T 15.1.7`).

---

## 4. EBS Test & Autonomous Inspection (`IN 11`, `IN 12`)

- **Inspection prerequisites:** Pre-inspection, Mechanical, Electrical/Accumulator, Autonomous System Inspection (ASI), and manual Brake Test must pass before the EBS Test.
- **EBS Test pass criteria (`IN 12`):**
  1. Accelerate autonomously in a straight line to **≥ 40 km/h (`11.11 m/s`)** within **20 m**.
  2. Upon RES emergency stop trigger, begin decelerating within **≤ 200 ms**.
  3. Come to a complete, controlled stop within **≤ 10 m** (dry surface target average deceleration **≥ 8.0 m/s²**).
  4. Transition cleanly to `AS_EMERGENCY`.

---

## 5. FSG Data Logger & RES CAN Interface (`T 14.2`)

Blueprint for the Phase 5 reference ECU emulator and sample DBC:

- **Bus:** 1 Mbit/s CAN (shared between Data Logger and RES), **Intel little-endian**, **100 ms** nominal cycle time.
- **`0x500` — DV Driving Dynamics 1 (8 bytes, mandatory):**
  - `Speed_actual` (u8, km/h), `Speed_target` (u8, km/h)
  - `Steering_angle_actual` (i8, 0.5 deg), `Steering_angle_target` (i8, 0.5 deg)
  - `Brake_hydr_actual` (u8, %), `Brake_hydr_target` (u8, %)
  - `Motor_moment_actual` (i8, %), `Motor_moment_target` (i8, %)
- **`0x501` — DV Driving Dynamics 2 (6 bytes, optional if sensors unavailable):**
  - `Acceleration_longitudinal` (i16, m/s², scale 1/512)
  - `Acceleration_lateral` (i16, m/s², scale 1/512)
  - `Yaw_rate` (i16, deg/s, scale 1/128)
- **`0x502` — DV System Status (5 bytes, mandatory):**
  - `AS_status` (3 bits), `ASB_EBS_state` (2 bits), `AMI_state` (3 bits)
  - `Steering_state` (1 bit), `Service_brake_state` (2 bits)
  - `Lap_counter` (4 bits), `Cones_count_actual` (8 bits), `Cones_count_all` (17 bits)
- **`0x511`–`0x515` — Custom ASF / FMEA signals (up to 8 bytes each, 100 ms):** Team-specific health/watchdog signals documented in the team's DBC.
