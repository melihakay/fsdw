# ROS 2 Interface Contract (`spec/topics.md`, v0.1.0 Draft)

All workbench topics live under `/fsdw`, grouped by publisher domain. The real car uses identical topic names via launch-file remapping so simulation and vehicle MCAP recordings align topic for topic.

## Naming, Units & Coordinate Rules

- **Pattern:** `/fsdw/<domain>/<component>/<stream>`, strictly lowercase `snake_case`.
- **Sensor components:** Match the `name` field in the vehicle profile, type first (e.g., `lidar_main`, `camera_front_left`, `imu_main`, `gnss_main`). The same string is used as the sensor's TF frame ID.
- **Units:** SI throughout (m, s, rad, rad/s, m/s, m/s², Nm).
- **Axes:** REP-103 (`x` forward, `y` left, `z` up; counter-clockwise yaw/steering positive).
- **Timestamps:** Measurement time — sim time in `step_synced` and `paced` modes, PTP/chrony-synced wall time in `realtime` compute-in-the-loop mode.
- **LiDAR de-skewing:** `sensor_msgs/PointCloud2` carries a per-point float32 field `t` (seconds offset from `header.stamp`, or `time` alias documented per preset).
- **Step-synced barrier:** In `step_synced` mode, the stack's `/fsdw/control/command` MUST stamp `header.stamp` with the simulation timestamp `t` of the sensor step it responds to.
- **Message definitions:** Standard `sensor_msgs`, `nav_msgs`, `geometry_msgs`, and `std_srvs` wherever they fit; Formula Student and workbench types live in the standalone `fsdw_msgs` repository (identical sources for Jazzy and Humble).

## QoS Profiles

| Category | Reliability | Durability | History / Depth |
| --- | --- | --- | --- |
| Sensors (`/fsdw/sensors/*`) | `BEST_EFFORT` | `VOLATILE` | `KEEP_LAST(5)` (SensorDataQoS) |
| Commands (`/fsdw/control/command`, `/fsdw/sim/manual_command`) | `RELIABLE` | `VOLATILE` | `KEEP_LAST(1)` |
| Module outputs & Mock (`/fsdw/perception/*`, `/fsdw/estimation/*`, `/fsdw/mapping/*`, `/fsdw/planning/*`, `/fsdw/mock/*`) | `RELIABLE` | `VOLATILE` | `KEEP_LAST(5)` |
| State, Mission, Race & Static (`/fsdw/vehicle/state`, `/fsdw/mission/state`, `/fsdw/as/status`, `/fsdw/race/state`, `/fsdw/sim/status`, `/fsdw/ecu/state`, `/tf_static`) | `RELIABLE` | `TRANSIENT_LOCAL` | `KEEP_LAST(1)` |
| Events & Laps (`/fsdw/race/events`, `/fsdw/race/laps`) | `RELIABLE` | `TRANSIENT_LOCAL` | `KEEP_LAST(100)` |

## Topic Map

| Domain | Topic | Type | Publisher → Subscriber |
| --- | --- | --- | --- |
| Sensors | `/fsdw/sensors/<lidar>/points` | `sensor_msgs/PointCloud2` | sim or driver → stack |
| Sensors | `/fsdw/sensors/<camera>/image_raw` | `sensor_msgs/Image` | sim or driver → stack |
| Sensors | `/fsdw/sensors/<camera>/image_raw/compressed` | `sensor_msgs/CompressedImage` | sim or driver → stack (compressed transport presets) |
| Sensors | `/fsdw/sensors/<camera>/camera_info` | `sensor_msgs/CameraInfo` | sim or driver → stack |
| Sensors | `/fsdw/sensors/<imu>/data` | `sensor_msgs/Imu` | sim or driver → stack |
| Sensors | `/fsdw/sensors/<gnss>/fix` | `sensor_msgs/NavSatFix` | sim or driver → stack |
| Sensors | `/fsdw/sensors/<gnss>/velocity` | `geometry_msgs/TwistWithCovarianceStamped` | sim or driver → stack |
| Sensors | `/fsdw/sensors/<gnss>/heading` | `fsdw_msgs/GnssHeading` | sim or driver → stack |
| Sensors | `/fsdw/sensors/<gnss>/status` | `fsdw_msgs/GnssStatus` | sim or driver → stack |
| Vehicle | `/fsdw/vehicle/wheel_speeds` | `fsdw_msgs/WheelSpeeds` | sim or VCU → stack |
| Vehicle | `/fsdw/vehicle/steering_angle` | `fsdw_msgs/SteeringAngle` | sim or VCU → stack |
| Vehicle | `/fsdw/vehicle/state` | `fsdw_msgs/VehicleState` | sim or VCU → stack |
| Mission | `/fsdw/mission/state` | `fsdw_msgs/Mission` | sim or VCU → stack |
| Control | `/fsdw/control/command` | `fsdw_msgs/ControlCommand` | stack → sim or VCU (ROS mode) |
| Control | `/fsdw/as/status` | `fsdw_msgs/AsStatus` | stack → sim or VCU |
| ECU (CAN mode) | `/fsdw/ecu/rx_command` | `fsdw_msgs/ControlCommand` | ECU emulator → recorder, evaluation |
| ECU (CAN mode) | `/fsdw/ecu/state` | `fsdw_msgs/EcuState` | ECU emulator → recorder, UI |
| ECU (CAN mode) | `/fsdw/ecu/bus_stats` | `fsdw_msgs/CanBusStats` | ECU emulator → recorder, UI |
| Module outputs | `/fsdw/perception/cones` | `fsdw_msgs/ConeArray` (`base_link`) | stack → recorder, evaluation |
| Module outputs | `/fsdw/estimation/odometry` | `nav_msgs/Odometry` (`odom` → `base_link`) | stack → recorder, evaluation |
| Module outputs | `/fsdw/mapping/cones` | `fsdw_msgs/ConeArray` (`map`) | stack → recorder, evaluation |
| Module outputs | `/fsdw/planning/path` | `nav_msgs/Path` (`map`) | stack → recorder, evaluation |
| Module outputs | `/fsdw/planning/trajectory` | `fsdw_msgs/Trajectory` (`map`) | stack → recorder, evaluation |
| Mock | `/fsdw/mock/perception/cones` | `fsdw_msgs/ConeArray` (`base_link`) | sim → stack (mock_perception mode) |
| Mock | `/fsdw/mock/estimation/odometry` | `nav_msgs/Odometry` | sim → stack (mock_state mode) |
| Mock | `/fsdw/mock/mapping/cones` | `fsdw_msgs/ConeArray` (`map`) | sim → stack (mock_state mode) |
| Ground truth | `/fsdw/ground_truth/odometry` | `nav_msgs/Odometry` (`map` → `gt_base_link`) | sim → recorder only |
| Ground truth | `/fsdw/ground_truth/cones` | `fsdw_msgs/ConeArray` (`map`) | sim → recorder only |
| Ground truth | `/fsdw/ground_truth/track/centerline` | `nav_msgs/Path` (`map`) | sim → recorder only |
| Ground truth | `/fsdw/ground_truth/labels/<camera>/boxes_2d` | `fsdw_msgs/BoundingBox2DArray` | sim → recorder only |
| Ground truth | `/fsdw/ground_truth/labels/<sensor>/boxes_3d` | `fsdw_msgs/BoundingBox3DArray` | sim → recorder only |
| Race control | `/fsdw/race/state` | `fsdw_msgs/RaceState` | sim → recorder, UI |
| Race control | `/fsdw/race/events` | `fsdw_msgs/RaceEvent` | sim → recorder, UI |
| Race control | `/fsdw/race/laps` | `fsdw_msgs/LapResult` | sim → recorder, UI |
| Sim control | `/fsdw/sim/manual_command` | `fsdw_msgs/ManualCommand` | UI, gamepad → sim |
| Sim control | `/fsdw/sim/status` | `fsdw_msgs/SimStatus` | sim → UI, CLI, recorder |
| Global | `/clock` | `rosgraph_msgs/Clock` | sim → all (sim modes) |
| Global | `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | sim (sensors + GT), stack (`map→odom→base_link`) |

## Sim Control Services

| Service | Type | Purpose |
| --- | --- | --- |
| `/fsdw/sim/set_drive_mode` | `fsdw_msgs/srv/SetDriveMode` | Switch between `manual`, `auto_follow`, `autonomous` |
| `/fsdw/sim/set_perception_mode` | `fsdw_msgs/srv/SetPerceptionMode` | Switch between `raw`, `mock_perception`, `mock_state` |
| `/fsdw/sim/set_target_speed` | `fsdw_msgs/srv/SetTargetSpeed` | Set auto-follow target speed and lateral acceleration cap |
| `/fsdw/sim/reset` | `fsdw_msgs/srv/ResetSim` | Reset simulation with optional track and seed |
| `/fsdw/sim/pause` | `std_srvs/srv/SetBool` | Pause (`true`) or resume (`false`) the simulation clock |
| `/fsdw/sim/stop` | `std_srvs/srv/Trigger` | Stop the active simulation session cleanly |

## TF Tree & Frame Ownership

- `map`: track origin (defined in the track YAML).
- `odom`: continuous local odometry frame.
- `base_link`: rear-axle center at ground level (`z = 0`).
- `<sensor_name>`: sensor optical or body frame matching the vehicle profile.
- `gt_base_link`: ground-truth vehicle frame published by the simulator so it never conflicts with the stack's `map → odom → base_link` tree.
- The simulator publishes `/tf_static` for `base_link → <sensor_name>` and `gt_base_link → gt_<sensor_name>` from vehicle profile extrinsics.

## Benchmark Isolation Rule

During benchmark runs, the runner inspects the ROS 2 graph and **fails the run** if any team stack node subscribes to `/fsdw/ground_truth/*` or `/fsdw/race/*`.

## Recording Profiles

| Profile | Included Topics |
| --- | --- |
| `ci_minimal` | `/clock`, `/tf`, `/tf_static`, `/fsdw/vehicle/*`, `/fsdw/mission/*`, `/fsdw/control/*`, `/fsdw/as/*`, `/fsdw/ecu/*`, `/fsdw/perception/*`, `/fsdw/estimation/*`, `/fsdw/mapping/*`, `/fsdw/planning/*`, `/fsdw/mock/*`, `/fsdw/ground_truth/odometry`, `/fsdw/ground_truth/cones`, `/fsdw/ground_truth/track/centerline`, `/fsdw/race/*`, `/fsdw/sim/status` |
| `debug_compressed` | `ci_minimal` + `/fsdw/sensors/*/image_raw/compressed`, `/fsdw/sensors/*/camera_info`, `/fsdw/sensors/*/points` (zstd MCAP chunks), `/fsdw/sensors/*/data`, `/fsdw/sensors/*/{fix,velocity,heading,status}` |
| `dataset_full` | `debug_compressed` + `/fsdw/sensors/*/image_raw`, `/fsdw/ground_truth/labels/*` |
