#pragma once

#include "fsdw_core/auto_follow.hpp"
#include "fsdw_core/lidar.hpp"
#include "fsdw_core/race_control.hpp"
#include "fsdw_core/sensors.hpp"
#include "fsdw_core/types.hpp"
#include "fsdw_core/vehicle_model.hpp"

#include <deque>
#include <memory>
#include <optional>
#include <string>

namespace fsdw {

struct OrchestratorConfig {
  std::string dynamics_backend{"single-track-mf"};
  ClockMode clock_mode{ClockMode::StepSynced};
  DriveMode drive_mode{DriveMode::AutoFollow};
  PerceptionMode perception_mode{PerceptionMode::Raw};
  double control_dt_s{0.05};       // 20 Hz control step
  double dynamics_dt_s{0.001};     // 1 kHz dynamics substep
  double steering_delay_ms{25.0};
  double brake_delay_ms{35.0};
  double drive_delay_ms{15.0};
  uint64_t seed{7};
  bool start_immediately{true};    // true skips 5 s AS_READY wait in fast headless sims
  LidarConfig lidar{};
};

class Orchestrator {
 public:
  Orchestrator(
      const Track& track,
      const DisciplineRules& rules,
      const VehicleParams& vehicle_params,
      const SensorNoiseConfig& sensor_cfg,
      const AutoFollowConfig& auto_follow_cfg,
      const OrchestratorConfig& orch_cfg);

  void reset(uint64_t seed);
  void set_drive_mode(DriveMode mode);
  void set_perception_mode(PerceptionMode mode);
  void set_target_speed(double target_speed_m_s, double max_lateral_accel_m_s2 = 0.0);

  // Execute one control step (control_dt_s) using 1 kHz dynamics substeps.
  // In Autonomous mode, pass the stack command (or nullopt on virtual deadline miss).
  StepOutput step(const std::optional<ControlCommand>& stack_cmd = std::nullopt);

  bool is_done() const;
  double sim_time() const { return sim_time_; }
  uint64_t step_count() const { return step_count_; }
  uint64_t deadline_misses() const { return deadline_misses_; }
  std::string dynamics_backend_name() const { return vehicle_->backend_name(); }
  const Track& track() const { return track_; }
  const std::vector<Cone>& live_cones() const { return race_.live_cones(); }
  const std::vector<LidarPoint>& lidar_points() const { return lidar_.points(); }
  std::string lidar_pointcloud2_bytes() const { return lidar_.pack_pointcloud2_bytes(); }
  RaceSummary race_summary() const { return race_.summary(); }

 private:
  ControlCommand apply_actuation_delays(const ControlCommand& raw);

  Track track_;
  DisciplineRules rules_;
  OrchestratorConfig cfg_;
  std::unique_ptr<IVehicleModel> vehicle_;
  RaceControl race_;
  AutoFollowController auto_follow_;
  SensorSuite sensors_;
  LidarRaycaster lidar_;

  double sim_time_{0.0};
  uint64_t step_count_{0};
  uint64_t deadline_misses_{0};
  ControlCommand last_valid_cmd_{};

  std::deque<double> steer_delay_q_;
  std::deque<double> drive_delay_q_;
  std::deque<double> brake_delay_q_;
  size_t steer_delay_steps_{0};
  size_t drive_delay_steps_{0};
  size_t brake_delay_steps_{0};
};

}  // namespace fsdw
