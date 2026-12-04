#include "fsdw_core/auto_follow.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace fsdw {

namespace {
double clamp(double v, double lo, double hi) {
  return std::max(lo, std::min(v, hi));
}
}  // namespace

AutoFollowController::AutoFollowController(const Track& track, const AutoFollowConfig& cfg)
    : path_(track.centerline), closed_loop_(track.closed_loop), cfg_(cfg) {
  reset();
}

void AutoFollowController::reset() {
  last_idx_ = 0;
}

void AutoFollowController::set_target_speed(double target_speed_m_s, double max_lateral_accel_m_s2) {
  cfg_.target_speed_m_s = std::max(0.0, target_speed_m_s);
  if (max_lateral_accel_m_s2 > 0.0) {
    cfg_.max_lateral_accel_m_s2 = max_lateral_accel_m_s2;
  }
}

size_t AutoFollowController::find_nearest_index(double x, double y) const {
  if (path_.empty()) return 0;
  // Arc-length bounded forward search (<= 12 m) so figure-8 self-intersections never skip a loop.
  const size_t n = path_.size();
  size_t best_idx = last_idx_;
  double best_d2 = std::numeric_limits<double>::max();
  double arc = 0.0;
  size_t idx = last_idx_;
  for (size_t step = 0; step < n; ++step) {
    const double dx = path_[idx].x - x;
    const double dy = path_[idx].y - y;
    const double d2 = dx * dx + dy * dy;
    if (d2 < best_d2) {
      best_d2 = d2;
      best_idx = idx;
    }
    size_t next_idx = idx + 1;
    if (next_idx >= n) {
      if (closed_loop_) {
        next_idx = 0;
      } else {
        break;
      }
    }
    arc += std::hypot(path_[next_idx].x - path_[idx].x, path_[next_idx].y - path_[idx].y);
    idx = next_idx;
    if (arc > 12.0 || idx == last_idx_) break;
  }
  return best_idx;
}

double AutoFollowController::estimate_curvature(size_t idx) const {
  const size_t n = path_.size();
  if (n < 3) return 0.0;
  size_t i0 = (idx == 0) ? (closed_loop_ ? n - 1 : 0) : idx - 1;
  size_t i1 = idx;
  size_t i2 = (idx + 1 >= n) ? (closed_loop_ ? 0 : n - 1) : idx + 1;
  if (i0 == i1 || i1 == i2) return 0.0;

  const auto& p0 = path_[i0];
  const auto& p1 = path_[i1];
  const auto& p2 = path_[i2];

  const double ax = p1.x - p0.x;
  const double ay = p1.y - p0.y;
  const double bx = p2.x - p1.x;
  const double by = p2.y - p1.y;
  const double cx = p2.x - p0.x;
  const double cy = p2.y - p0.y;

  const double area2 = std::abs(ax * cy - ay * cx);
  const double denom = std::hypot(ax, ay) * std::hypot(bx, by) * std::hypot(cx, cy);
  if (denom < 1e-6) return 0.0;
  return 2.0 * area2 / denom;
}

ControlCommand AutoFollowController::compute(
    const VehicleDynamicsState& state, double stamp, bool request_stop) {
  ControlCommand cmd{};
  cmd.stamp = stamp;
  cmd.longitudinal_mode = LongitudinalMode::Acceleration;

  if (path_.size() < 2) {
    cmd.acceleration = -cfg_.max_decel_m_s2;
    return cmd;
  }

  last_idx_ = find_nearest_index(state.pose.x, state.pose.y);
  const double speed = std::max(0.0, state.vx);
  const double lookahead = cfg_.lookahead_min_m + cfg_.lookahead_gain_s * speed;

  // March along path to find lookahead target point
  size_t target_idx = last_idx_;
  double acc_dist = 0.0;
  const size_t n = path_.size();
  while (acc_dist < lookahead) {
    size_t next_idx = target_idx + 1;
    if (next_idx >= n) {
      if (closed_loop_) {
        next_idx = 0;
      } else {
        break;
      }
    }
    acc_dist += std::hypot(
        path_[next_idx].x - path_[target_idx].x, path_[next_idx].y - path_[target_idx].y);
    target_idx = next_idx;
    if (target_idx == last_idx_) break;
  }

  Vec2 tgt = path_[target_idx];
  // Apply optional lateral offset perpendicular to local path tangent
  if (std::abs(cfg_.lateral_offset_m) > 1e-6) {
    size_t nxt = (target_idx + 1 < n) ? target_idx + 1 : (closed_loop_ ? 0 : target_idx);
    size_t prv = (target_idx > 0) ? target_idx - 1 : (closed_loop_ ? n - 1 : target_idx);
    const double tx = path_[nxt].x - path_[prv].x;
    const double ty = path_[nxt].y - path_[prv].y;
    const double tlen = std::hypot(tx, ty);
    if (tlen > 1e-6) {
      tgt.x += -ty / tlen * cfg_.lateral_offset_m;
      tgt.y += tx / tlen * cfg_.lateral_offset_m;
    }
  }

  // Transform target into rear-axle vehicle frame
  const double dx = tgt.x - state.pose.x;
  const double dy = tgt.y - state.pose.y;
  const double cos_y = std::cos(-state.pose.yaw);
  const double sin_y = std::sin(-state.pose.yaw);
  const double lx = dx * cos_y - dy * sin_y;
  const double ly = dx * sin_y + dy * cos_y;
  const double ld2 = std::max(0.25, lx * lx + ly * ly);

  // Pure pursuit steering law
  const double curvature_pp = 2.0 * ly / ld2;
  const double steer = std::atan(cfg_.wheelbase_m * curvature_pp);
  cmd.steering_angle = clamp(steer, -cfg_.max_steering_rad, cfg_.max_steering_rad);

  // Curvature-limited speed profile (look ahead a few waypoints)
  double max_kappa = std::abs(estimate_curvature(last_idx_));
  for (size_t k = 1; k <= 4; ++k) {
    size_t idx = last_idx_ + k;
    if (closed_loop_) {
      idx %= n;
    } else if (idx >= n) {
      break;
    }
    max_kappa = std::max(max_kappa, std::abs(estimate_curvature(idx)));
  }

  double v_ref = cfg_.target_speed_m_s;
  if (max_kappa > 1e-4) {
    v_ref = std::min(v_ref, std::sqrt(cfg_.max_lateral_accel_m_s2 / max_kappa));
  }

  if (request_stop) {
    v_ref = 0.0;
  } else if (!closed_loop_ && cfg_.stop_at_end) {
    double rem_dist = 0.0;
    for (size_t i = last_idx_; i + 1 < n; ++i) {
      rem_dist += std::hypot(path_[i + 1].x - path_[i].x, path_[i + 1].y - path_[i].y);
    }
    const double d_avail = std::max(0.0, rem_dist - cfg_.brake_margin_m);
    const double v_brake = std::sqrt(2.0 * 0.65 * cfg_.max_decel_m_s2 * d_avail);
    v_ref = std::min(v_ref, v_brake);
  }

  const double a_cmd = cfg_.kp_speed * (v_ref - speed);
  cmd.acceleration = clamp(a_cmd, -cfg_.max_decel_m_s2, cfg_.max_accel_m_s2);
  if (request_stop && speed > 0.05) {
    cmd.acceleration = -0.8 * cfg_.max_decel_m_s2;
  }
  return cmd;
}

}  // namespace fsdw
