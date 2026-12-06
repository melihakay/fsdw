#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace fsdw {

enum class ClockMode : uint8_t { StepSynced = 0, Paced = 1, Realtime = 2 };
enum class DriveMode : uint8_t { Manual = 0, AutoFollow = 1, Autonomous = 2 };
enum class PerceptionMode : uint8_t { Raw = 0, MockPerception = 1, MockState = 2 };

enum class AsState : uint8_t {
  Unknown = 0,
  Off = 1,
  Ready = 2,
  Driving = 3,
  Emergency = 4,
  Finished = 5
};

enum class EbsState : uint8_t {
  Unknown = 0,
  Unavailable = 1,
  Armed = 2,
  Activated = 3
};

enum class ConeColor : uint8_t {
  Unknown = 0,
  Blue = 1,
  Yellow = 2,
  OrangeSmall = 3,
  OrangeLarge = 4
};

enum class RaceStatus : uint8_t {
  Idle = 0,
  Armed = 1,
  Running = 2,
  Finished = 3,
  Dnf = 4,
  Emergency = 5
};

enum class RaceEventType : uint8_t {
  Unknown = 0,
  Start = 1,
  LapComplete = 2,
  SectorComplete = 3,
  ConeHit = 4,
  OffCourse = 5,
  Finish = 6,
  Dnf = 7,
  Emergency = 8,
  FaultInjected = 9,
  DeadlineMiss = 10,
  AsStateChange = 11,
  ObstacleCollision = 12
};

enum class LongitudinalMode : uint8_t { Acceleration = 0, Torque = 1 };

struct Vec2 {
  double x{0.0};
  double y{0.0};
};

struct Vec3 {
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct Pose6Dof {
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double roll{0.0};
  double pitch{0.0};
  double yaw{0.0};
};

struct ControlCommand {
  double stamp{0.0};
  double steering_angle{0.0};           // rad, positive left (REP-103)
  double steering_angle_velocity{0.0};  // rad/s, 0 = unconstrained
  LongitudinalMode longitudinal_mode{LongitudinalMode::Acceleration};
  double acceleration{0.0};             // m/s^2
  double drive_torque{0.0};             // Nm
  double brake{0.0};                    // [0.0, 1.0]
};

struct WheelStates {
  double fl_rad_s{0.0};
  double fr_rad_s{0.0};
  double rl_rad_s{0.0};
  double rr_rad_s{0.0};
  double steering_angle{0.0};
  double motor_torque{0.0};
};

struct VehicleDynamicsState {
  double time{0.0};
  Pose6Dof pose{};
  double vx{0.0};          // body-frame longitudinal speed (m/s)
  double vy{0.0};          // body-frame lateral speed (m/s)
  double yaw_rate{0.0};    // rad/s
  double ax{0.0};          // body-frame longitudinal accel (m/s^2)
  double ay{0.0};          // body-frame lateral accel (m/s^2)
  double az{0.0};          // body-frame vertical accel (m/s^2)
  double roll_rate{0.0};
  double pitch_rate{0.0};
  WheelStates wheels{};
};

struct Cone {
  int32_t id{-1};
  double x{0.0};
  double y{0.0};
  double z{0.0};
  ConeColor color{ConeColor::Unknown};
  bool knocked_over{false};
  double roll{0.0};
  double pitch{0.0};
  double yaw{0.0};
  double vx{0.0};
  double vy{0.0};
  bool dragged{false};
  double drag_local_x{0.0};
  double drag_local_y{0.0};
  double drag_local_z{0.0};
};

struct TimingLine {
  std::string name;
  std::string role;  // start, finish, start_finish, sector, stop_zone
  Vec2 p1{};
  Vec2 p2{};
};

// 3D oriented bounding box static map obstacle (wall, concrete barrier, tent, building).
// (x, y, z) is the bottom-center of the box in right-handed ENU; yaw is CCW rad around +Z.
struct StaticObstacle {
  int32_t id{-1};
  std::string name;
  std::string kind{"wall"};
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double yaw{0.0};
  double length_x{4.0};
  double width_y{0.4};
  double height_z{1.5};
  float reflectivity{95.0f};
  bool collidable{true};
};

struct Track {
  std::string name;
  std::string discipline;
  bool closed_loop{false};
  Pose6Dof start_pose{};
  std::vector<TimingLine> timing_lines;
  std::vector<Cone> cones;
  std::vector<Vec2> centerline;
  std::vector<StaticObstacle> obstacles;
};

struct ScoringConfig {
  std::string formula{"quadratic"};  // "quadratic" (FSG D9.1.1) or "linear" (FSG D9.3.2)
  double max_points{75.0};
  double p_min_ratio{0.05};
  double t_max_factor{2.25};
  double per_lap_bonus_points{0.0};
  bool unsafe_stop_is_dq{true};
  double unsafe_stop_penalty_points{0.0};
  double reference_t_min_s{0.0};  // optional fixed reference T_min for offline scoring
};

struct DisciplineRules {
  std::string discipline{"acceleration"};
  uint32_t laps{1};
  bool separate_exploration_lap{false};
  double cone_hit_penalty_s{2.0};
  double off_course_penalty_s{0.0};
  bool off_course_is_dnf{true};
  double dnf_timeout_s{25.0};
  bool stop_required{true};
  double stop_max_distance_m{100.0};
  double stop_max_time_s{15.0};
  double stop_max_speed_m_s{0.1};
  double small_cone_radius_m{0.114};
  double large_cone_radius_m{0.1425};
  double min_ready_dwell_s{5.0};
  double max_ebs_reaction_ms{200.0};
  double vehicle_length_m{2.9};
  double vehicle_width_m{1.4};
  double wheelbase_m{1.55};
  double track_width_m{1.22};
  double track_half_width_m{1.8};  // fallback corridor half-width when centerline used
  ScoringConfig scoring{};
};

struct RaceEvent {
  double time{0.0};
  RaceEventType type{RaceEventType::Unknown};
  int32_t cone_id{-1};
  double penalty_seconds{0.0};
  Vec3 location{};
  std::string details;
};

struct LapResult {
  uint32_t lap_number{0};
  bool is_exploration_lap{false};
  double lap_time{0.0};
  std::vector<double> sector_times;
  uint32_t cones_hit{0};
  uint32_t off_course_count{0};
  double penalty_time{0.0};
  bool valid{true};
};

struct RaceSummary {
  RaceStatus status{RaceStatus::Idle};
  AsState as_state{AsState::Off};
  EbsState ebs_state{EbsState::Armed};
  uint32_t current_lap{0};
  uint32_t total_laps{1};
  double elapsed_time{0.0};
  double current_lap_time{0.0};
  uint32_t cones_hit{0};
  uint32_t off_course_count{0};
  double penalty_time{0.0};
  double corrected_time{0.0};
  double score{0.0};
  double progress{0.0};
  bool stopped_cleanly{false};
};

struct ImuMeasurement {
  double time{0.0};
  Vec3 linear_acceleration{};
  Vec3 angular_velocity{};
};

struct GnssMeasurement {
  double time{0.0};
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double vx{0.0};
  double vy{0.0};
  double heading{0.0};
  uint8_t rtk_status{3};  // 3 = RTK_FIXED
};

struct DetectedCone {
  int32_t id{-1};
  ConeColor color{ConeColor::Unknown};
  double x{0.0};  // base_link frame
  double y{0.0};
  double z{0.0};
  double confidence{1.0};
};

struct StepOutput {
  double sim_time{0.0};
  uint64_t step_count{0};
  VehicleDynamicsState ground_truth{};
  ControlCommand applied_command{};
  ImuMeasurement imu{};
  GnssMeasurement gnss{};
  std::vector<DetectedCone> mock_cones;
  RaceSummary race{};
  std::vector<RaceEvent> new_events;
  std::vector<LapResult> new_laps;
  bool deadline_missed{false};
};

}  // namespace fsdw
