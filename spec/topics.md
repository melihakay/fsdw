# ROS 2 Interface Contract (`spec/topics.md`, v0.1.0 Draft)

All workbench topics live under `/fsw`, grouped by publisher domain. The real car uses identical topic names via launch-file remapping so simulation and vehicle MCAP recordings align topic for topic.

## Naming, Units & Coordinate Rules

- **Pattern:** `/fsw/<domain>/<component>/<stream>`, strictly lowercase `snake_case`.
- **Sensor components:** Match the `name` field in the vehicle profile, type first (e.g., `lidar_main`, `camera_front_left`, `imu_main`, `gnss_main`). The same string is used as the sensor's TF frame ID.
- **Units:** SI throughout (m, s, rad, rad/s, m/s, m/s², Nm).
- **Axes:** REP-103 (`x` forward, `y` left, `z` up; counter-clockwise yaw/steering positive).
- **Timestamps:** Measurement time — sim time in `step_synced` and `paced` modes, PTP/chrony-synced wall time in `realtime` compute-in-the-loop mode.
- **LiDAR de-skewing:** `sensor_msgs/PointCloud2` carries a per-point float32 field `t` (seconds offset from `header.stamp`, or `time` alias documented per preset).
- **Step-synced barrier:** In `step_synced` mode, the stack's `/fsw/control/command` MUST stamp `header.stamp` with the simulation timestamp `t` of the sensor step it responds to.
- **Message definitions:** Standard `sensor_msgs`, `nav_msgs`, `geometry_msgs`, and `std_srvs` wherever they fit; Formula Student and workbench types live in the standalone `fsw_msgs` repository (identical sources for Jazzy and Humble).

## QoS Profiles

| Category | Reliability | Durability | History / Depth |
| --- | --- | --- | --- |
| Sensors (`/fsw/sensors/*`) | `BEST_EFFORT` | `VOLATILE` | `KEEP_LAST(5)` (SensorDataQoS) |
| Commands (`/fsw/control/command`, `/fsw/sim/manual_command`) | `RELIABLE` | `VOLATILE` | `KEEP_LAST(1)` |
| Module outputs & Mock (`/fsw/perception/*`, `/fsw/estimation/*`, `/fsw/mapping/*`, `/fsw/planning/*`, `/fsw/mock/*`) | `RELIABLE` | `VOLATILE` | `KEEP_LAST(5)` |
| State, Mission, Race & Static (`/fsw/vehicle/state`, `/fsw/mission/state`, `/fsw/as/status`, `/fsw/race/state`, `/fsw/sim/status`, `/fsw/ecu/state`, `/tf_static`) | `RELIABLE` | `TRANSIENT_LOCAL` | `KEEP_LAST(1)` |
| Events & Laps (`/fsw/race/events`, `/fsw/race/laps`) | `RELIABLE` | `TRANSIENT_LOCAL` | `KEEP_LAST(100)` |

## Topic Map

| Domain | Topic | Type | Publisher → Subscriber |
| --- | --- | --- | --- |
| Sensors | `/fsw/sensors/<lidar>/points` | `sensor_msgs/PointCloud2` | sim or driver → stack |
| Sensors | `/fsw/sensors/<camera>/image_raw` | `sensor_msgs/Image` | sim or driver → stack |
| Sensors | `/fsw/sensors/<camera>/image_raw/compressed` | `sensor_msgs/CompressedImage` | sim or driver → stack (compressed transport presets) |
| Sensors | `/fsw/sensors/<camera>/camera_info` | `sensor_msgs/CameraInfo` | sim or driver → stack |
| Sensors | `/fsw/sensors/<imu>/data` | `sensor_msgs/Imu` | sim or driver → stack |
| Sensors | `/fsw/sensors/<gnss>/fix` | `sensor_msgs/NavSatFix` | sim or driver → stack |
| Sensors | `/fsw/sensors/<gnss>/velocity` | `geometry_msgs/TwistWithCovarianceStamped` | sim or driver → stack |
| Sensors | `/fsw/sensors/<gnss>/heading` | `fsw_msgs/GnssHeading` | sim or driver → stack |
| Sensors | `/fsw/sensors/<gnss>/status` | `fsw_msgs/GnssStatus` | sim or driver → stack |
| Vehicle | `/fsw/vehicle/wheel_speeds` | `fsw_msgs/WheelSpeeds` | sim or VCU → stack |
| Vehicle | `/fsw/vehicle/steering_angle` | `fsw_msgs/SteeringAngle` | sim or VCU → stack |
| Vehicle | `/fsw/vehicle/state` | `fsw_msgs/VehicleState` | sim or VCU → stack |
| Mission | `/fsw/mission/state` | `fsw_msgs/Mission` | sim or VCU → stack |
| Control | `/fsw/control/command` | `fsw_msgs/ControlCommand` | stack → sim or VCU (ROS mode) |
| Control | `/fsw/as/status` | `fsw_msgs/AsStatus` | stack → sim or VCU |
| ECU (CAN mode) | `/fsw/ecu/rx_command` | `fsw_msgs/ControlCommand` | ECU emulator → recorder, evaluation |
| ECU (CAN mode) | `/fsw/ecu/state` | `fsw_msgs/EcuState` | ECU emulator → recorder, UI |
| ECU (CAN mode) | `/fsw/ecu/bus_stats` | `fsw_msgs/CanBusStats` | ECU emulator → recorder, UI |
| Module outputs | `/fsw/perception/cones` | `fsw_msgs/ConeArray` (`base_link`) | stack → recorder, evaluation |
| Module outputs | `/fsw/estimation/odometry` | `nav_msgs/Odometry` (`odom` → `base_link`) | stack → recorder, evaluation |
| Module outputs | `/fsw/mapping/cones` | `fsw_msgs/ConeArray` (`map`) | stack → recorder, evaluation |
| Module outputs | `/fsw/planning/path` | `nav_msgs/Path` (`map`) | stack → recorder, evaluation |
| Module outputs | `/fsw/planning/trajectory` | `fsw_msgs/Trajectory` (`map`) | stack → recorder, evaluation |
| Mock | `/fsw/mock/perception/cones` | `fsw_msgs/ConeArray` (`base_link`) | sim → stack (mock_perception mode) |
| Mock | `/fsw/mock/estimation/odometry` | `nav_msgs/Odometry` | sim → stack (mock_state mode) |
| Mock | `/fsw/mock/mapping/cones` | `fsw_msgs/ConeArray` (`map`) | sim → stack (mock_state mode) |
| Ground truth | `/fsw/ground_truth/odometry` | `nav_msgs/Odometry` (`map` → `gt_base_link`) | sim → recorder only |
| Ground truth | `/fsw/ground_truth/cones` | `fsw_msgs/ConeArray` (`map`) | sim → recorder only |
| Ground truth | `/fsw/ground_truth/track/centerline` | `nav_msgs/Path` (`map`) | sim → recorder only |
| Ground truth | `/fsw/ground_truth/labels/<camera>/boxes_2d` | `fsw_msgs/BoundingBox2DArray` | sim → recorder only |
| Ground truth | `/fsw/ground_truth/labels/<sensor>/boxes_3d` | `fsw_msgs/BoundingBox3DArray` | sim → recorder only |
| Race control | `/fsw/race/state` | `fsw_msgs/RaceState` | sim → recorder, UI |
| Race control | `/fsw/race/events` | `fsw_msgs/RaceEvent` | sim → recorder, UI |
| Race control | `/fsw/race/laps` | `fsw_msgs/LapResult` | sim → recorder, UI |
| Sim control | `/fsw/sim/manual_command` | `fsw_msgs/ManualCommand` | UI, gamepad → sim |
| Sim control | `/fsw/sim/status` | `fsw_msgs/SimStatus` | sim → UI, CLI, recorder |
| Global | `/clock` | `rosgraph_msgs/Clock` | sim → all (sim modes) |
| Global | `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | sim (sensors + GT), stack (`map→odom→base_link`) |

## Sim Control Services

| Service | Type | Purpose |
| --- | --- | --- |
| `/fsw/sim/set_drive_mode` | `fsw_msgs/srv/SetDriveMode` | Switch between `manual`, `auto_follow`, `autonomous` |
| `/fsw/sim/set_perception_mode` | `fsw_msgs/srv/SetPerceptionMode` | Switch between `raw`, `mock_perception`, `mock_state` |
| `/fsw/sim/set_target_speed` | `fsw_msgs/srv/SetTargetSpeed` | Set auto-follow target speed and lateral acceleration cap |
| `/fsw/sim/reset` | `fsw_msgs/srv/ResetSim` | Reset simulation with optional track and seed |
| `/fsw/sim/pause` | `std_srvs/srv/SetBool` | Pause (`true`) or resume (`false`) the simulation clock |
| `/fsw/sim/stop` | `std_srvs/srv/Trigger` | Stop the active simulation session cleanly |

## TF Tree & Frame Ownership

- `map`: track origin (defined in the track YAML).
- `odom`: continuous local odometry frame.
- `base_link`: rear-axle center at ground level (`z = 0`).
- `<sensor_name>`: sensor optical or body frame matching the vehicle profile.
- `gt_base_link`: ground-truth vehicle frame published by the simulator so it never conflicts with the stack's `map → odom → base_link` tree.
- The simulator publishes `/tf_static` for `base_link → <sensor_name>` and `gt_base_link → gt_<sensor_name>` from vehicle profile extrinsics.

## Benchmark Isolation Rule

During benchmark runs, the runner inspects the ROS 2 graph and **fails the run** if any team stack node subscribes to `/fsw/ground_truth/*` or `/fsw/race/*`.

## Recording Profiles

| Profile | Included Topics |
| --- | --- |
| `ci_minimal` | `/clock`, `/tf`, `/tf_static`, `/fsw/vehicle/*`, `/fsw/mission/*`, `/fsw/control/*`, `/fsw/as/*`, `/fsw/ecu/*`, `/fsw/perception/*`, `/fsw/estimation/*`, `/fsw/mapping/*`, `/fsw/planning/*`, `/fsw/mock/*`, `/fsw/ground_truth/odometry`, `/fsw/ground_truth/cones`, `/fsw/ground_truth/track/centerline`, `/fsw/race/*`, `/fsw/sim/status` |
| `debug_compressed` | `ci_minimal` + `/fsw/sensors/*/image_raw/compressed`, `/fsw/sensors/*/camera_info`, `/fsw/sensors/*/points` (zstd MCAP chunks), `/fsw/sensors/*/data`, `/fsw/sensors/*/{fix,velocity,heading,status}` |
| `dataset_full` | `debug_compressed` + `/fsw/sensors/*/image_raw`, `/fsw/ground_truth/labels/*` |
