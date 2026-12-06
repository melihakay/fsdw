#pragma once

#include "fsdw_core/types.hpp"

#include <vector>

namespace fsdw {

// Rule-faithful Formula Student Driverless referee (FSG 2026/2027 & FS-AI).
// Reads ground-truth dynamics only.
class RaceControl {
 public:
  RaceControl(const Track& track, const DisciplineRules& rules);

  void reset(bool start_immediately = false);

  // Trigger AS state transitions (T 14.9 enforces 5.0 s AS_READY dwell unless bypassed for unit tests).
  void set_as_ready(double sim_time);
  bool trigger_go_signal(double sim_time, bool enforce_ready_dwell = true);
  void trigger_emergency(double sim_time, const std::string& reason);
  void notify_stack_finished(double sim_time);
  void log_deadline_miss(double sim_time);
  void log_fault_injected(double sim_time, const std::string& details);

  // Advance referee by one dynamics substep (dt = 0.001 s).
  void update(const VehicleDynamicsState& state, double dt, bool ranked = true);

  RaceSummary summary() const;
  bool waiting_for_stop() const { return waiting_for_stop_; }
  const std::vector<Cone>& live_cones() const { return cones_; }
  std::vector<RaceEvent> drain_events();
  std::vector<LapResult> drain_laps();

  static double compute_discipline_score(
      const ScoringConfig& cfg,
      double corrected_time_s,
      uint32_t completed_laps,
      bool stopped_cleanly,
      bool finished_valid);

 private:
  void check_timing_lines(const Pose6Dof& prev, const Pose6Dof& curr, double prev_t, double curr_t, bool ranked);
  void check_cone_hits(const VehicleDynamicsState& state);
  void check_obstacle_collisions(const VehicleDynamicsState& state);
  void update_cone_dynamics(const VehicleDynamicsState& state, double dt);
  void check_off_course(const VehicleDynamicsState& state);
  void check_stop_after_finish(const VehicleDynamicsState& state);
  double compute_progress(const Pose6Dof& pose) const;
  bool point_outside_corridor(double x, double y) const;

  Track track_;
  DisciplineRules rules_;
  std::vector<Cone> cones_;

  RaceStatus status_{RaceStatus::Idle};
  AsState as_state_{AsState::Off};
  EbsState ebs_state_{EbsState::Armed};
  double ready_entered_time_{-1.0};
  double run_start_time_{-1.0};
  double lap_start_time_{-1.0};
  double finish_cross_time_{-1.0};
  Vec2 finish_cross_pos_{};
  double finish_travel_distance_{0.0};

  bool has_prev_pose_{false};
  Pose6Dof prev_pose_{};
  double prev_time_{0.0};
  bool currently_off_course_{false};

  uint32_t current_lap_{0};
  uint32_t lap_cones_hit_{0};
  uint32_t lap_off_course_{0};
  double lap_penalty_time_{0.0};

  uint32_t total_cones_hit_{0};
  uint32_t total_off_course_{0};
  double total_penalty_time_{0.0};
  double elapsed_time_{0.0};
  double current_lap_time_{0.0};
  double progress_{0.0};
  bool stopped_cleanly_{false};
  bool start_crossed_{false};
  bool waiting_for_stop_{false};

  std::vector<RaceEvent> pending_events_;
  std::vector<LapResult> pending_laps_;
};

}  // namespace fsdw
