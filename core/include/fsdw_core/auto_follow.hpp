#pragma once

#include "fsdw_core/types.hpp"

#include <random>
#include <vector>

namespace fsdw {

struct AutoFollowConfig {
  double target_speed_m_s{12.0};
  double max_lateral_accel_m_s2{8.0};
  double lookahead_min_m{2.2};
  double lookahead_gain_s{0.28};
  double kp_speed{2.5};
  double max_accel_m_s2{10.0};
  double max_decel_m_s2{12.0};
  double max_steering_rad{0.45};
  double wheelbase_m{1.55};
  double lateral_offset_m{0.0};
  bool stop_at_end{true};
  double brake_margin_m{2.0};
};

class AutoFollowController {
 public:
  AutoFollowController(const Track& track, const AutoFollowConfig& cfg);

  void reset();
  void set_target_speed(double target_speed_m_s, double max_lateral_accel_m_s2 = 0.0);
  ControlCommand compute(const VehicleDynamicsState& state, double stamp, bool request_stop = false);

 private:
  size_t find_nearest_index(double x, double y) const;
  double estimate_curvature(size_t idx) const;

  std::vector<Vec2> path_;
  bool closed_loop_{false};
  AutoFollowConfig cfg_;
  size_t last_idx_{0};
};

}  // namespace fsdw
