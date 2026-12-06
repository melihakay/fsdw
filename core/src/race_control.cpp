#include "fsdw_core/race_control.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace fsdw {

namespace {

// Returns intersection parameter u in [0, 1] along segment A->B if it crosses segment C->D.
bool segment_intersection_t(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d, double& u_out) {
  const double r_x = b.x - a.x;
  const double r_y = b.y - a.y;
  const double s_x = d.x - c.x;
  const double s_y = d.y - c.y;
  const double denom = r_x * s_y - r_y * s_x;
  if (std::abs(denom) < 1e-12) return false;
  const double qp_x = c.x - a.x;
  const double qp_y = c.y - a.y;
  const double u = (qp_x * s_y - qp_y * s_x) / denom;
  const double v = (qp_x * r_y - qp_y * r_x) / denom;
  if (u >= 0.0 && u <= 1.0 && v >= 0.0 && v <= 1.0) {
    u_out = u;
    return true;
  }
  return false;
}

double point_segment_dist_sq(double px, double py, const Vec2& a, const Vec2& b) {
  const double abx = b.x - a.x;
  const double aby = b.y - a.y;
  const double len_sq = abx * abx + aby * aby;
  if (len_sq < 1e-12) {
    const double dx = px - a.x;
    const double dy = py - a.y;
    return dx * dx + dy * dy;
  }
  const double t = std::max(0.0, std::min(1.0, ((px - a.x) * abx + (py - a.y) * aby) / len_sq));
  const double cx = a.x + t * abx;
  const double cy = a.y + t * aby;
  const double dx = px - cx;
  const double dy = py - cy;
  return dx * dx + dy * dy;
}

// Exact 2D Separating Axis Theorem (SAT) overlap test for two yaw-oriented rectangles (OBBs).
bool obb_overlap_2d(
    double ax, double ay, double ayaw, double ahx, double ahy,
    double bx, double by, double byaw, double bhx, double bhy) {
  const double ca = std::cos(ayaw), sa = std::sin(ayaw);
  const double cb = std::cos(byaw), sb = std::sin(byaw);
  const double dx = bx - ax;
  const double dy = by - ay;
  const double axes[4][2] = {{ca, sa}, {-sa, ca}, {cb, sb}, {-sb, cb}};
  for (const auto& axis : axes) {
    const double ux = axis[0], uy = axis[1];
    const double dist = std::abs(dx * ux + dy * uy);
    const double ra = ahx * std::abs(ca * ux + sa * uy) + ahy * std::abs(-sa * ux + ca * uy);
    const double rb = bhx * std::abs(cb * ux + sb * uy) + bhy * std::abs(-sb * ux + cb * uy);
    if (dist > ra + rb) return false;
  }
  return true;
}

}  // namespace

RaceControl::RaceControl(const Track& track, const DisciplineRules& rules)
    : track_(track), rules_(rules), cones_(track.cones) {
  reset(false);
}

void RaceControl::reset(bool start_immediately) {
  cones_ = track_.cones;
  for (auto& c : cones_) {
    c.knocked_over = false;
  }
  pending_events_.clear();
  pending_laps_.clear();

  status_ = start_immediately ? RaceStatus::Running : RaceStatus::Idle;
  as_state_ = start_immediately ? AsState::Driving : AsState::Off;
  ebs_state_ = EbsState::Armed;
  ready_entered_time_ = -1.0;
  run_start_time_ = -1.0;
  lap_start_time_ = -1.0;
  finish_cross_time_ = -1.0;
  finish_cross_pos_ = Vec2{};
  finish_travel_distance_ = 0.0;

  has_prev_pose_ = false;
  prev_pose_ = Pose6Dof{};
  prev_time_ = 0.0;
  currently_off_course_ = false;

  current_lap_ = 0;
  lap_cones_hit_ = 0;
  lap_off_course_ = 0;
  lap_penalty_time_ = 0.0;

  total_cones_hit_ = 0;
  total_off_course_ = 0;
  total_penalty_time_ = 0.0;
  elapsed_time_ = 0.0;
  current_lap_time_ = 0.0;
  progress_ = 0.0;
  stopped_cleanly_ = false;
  start_crossed_ = false;
  waiting_for_stop_ = false;
}

void RaceControl::set_as_ready(double sim_time) {
  if (as_state_ == AsState::Off) {
    as_state_ = AsState::Ready;
    status_ = RaceStatus::Armed;
    ready_entered_time_ = sim_time;
    pending_events_.push_back(RaceEvent{
        sim_time, RaceEventType::AsStateChange, -1, 0.0, Vec3{}, "AS_OFF -> AS_READY"});
  }
}

bool RaceControl::trigger_go_signal(double sim_time, bool enforce_ready_dwell) {
  if (as_state_ != AsState::Ready) return false;
  if (enforce_ready_dwell && (sim_time - ready_entered_time_ < rules_.min_ready_dwell_s)) {
    return false;
  }
  as_state_ = AsState::Driving;
  status_ = RaceStatus::Running;
  pending_events_.push_back(RaceEvent{
      sim_time, RaceEventType::AsStateChange, -1, 0.0, Vec3{}, "AS_READY -> AS_DRIVING (RES GO)"});
  return true;
}

void RaceControl::trigger_emergency(double sim_time, const std::string& reason) {
  as_state_ = AsState::Emergency;
  ebs_state_ = EbsState::Activated;
  status_ = RaceStatus::Emergency;
  pending_events_.push_back(RaceEvent{
      sim_time, RaceEventType::Emergency, -1, 0.0, Vec3{prev_pose_.x, prev_pose_.y, 0.0}, reason});
}

void RaceControl::notify_stack_finished(double sim_time) {
  if (waiting_for_stop_ && stopped_cleanly_) {
    as_state_ = AsState::Finished;
    status_ = RaceStatus::Finished;
    pending_events_.push_back(RaceEvent{
        sim_time, RaceEventType::AsStateChange, -1, 0.0, Vec3{prev_pose_.x, prev_pose_.y, 0.0},
        "AS_DRIVING -> AS_FINISHED"});
  }
}

void RaceControl::log_deadline_miss(double sim_time) {
  pending_events_.push_back(RaceEvent{
      sim_time, RaceEventType::DeadlineMiss, -1, 0.0, Vec3{prev_pose_.x, prev_pose_.y, 0.0},
      "control_deadline_miss"});
}

void RaceControl::log_fault_injected(double sim_time, const std::string& details) {
  pending_events_.push_back(RaceEvent{
      sim_time, RaceEventType::FaultInjected, -1, 0.0, Vec3{prev_pose_.x, prev_pose_.y, 0.0}, details});
}

void RaceControl::update(const VehicleDynamicsState& state, double dt, bool ranked) {
  if (status_ == RaceStatus::Finished || status_ == RaceStatus::Dnf || status_ == RaceStatus::Emergency) {
    return;
  }

  if (status_ == RaceStatus::Running) {
    if (has_prev_pose_) {
      check_timing_lines(prev_pose_, state.pose, prev_time_, state.time, ranked);
    }

    check_cone_hits(state);
    update_cone_dynamics(state, dt);
    check_obstacle_collisions(state);
    if (status_ == RaceStatus::Emergency) {
      prev_pose_ = state.pose;
      prev_time_ = state.time;
      has_prev_pose_ = true;
      return;
    }
    check_off_course(state);
    progress_ = compute_progress(state.pose);

    if (start_crossed_ && !waiting_for_stop_) {
      elapsed_time_ = state.time - run_start_time_;
      current_lap_time_ = state.time - lap_start_time_;
      if (elapsed_time_ > rules_.dnf_timeout_s) {
        status_ = RaceStatus::Dnf;
        pending_events_.push_back(RaceEvent{
            state.time, RaceEventType::Dnf, -1, 0.0, Vec3{state.pose.x, state.pose.y, 0.0},
            "dnf_timeout_exceeded"});
      }
    }

    if (waiting_for_stop_) {
      const double step_dist = std::hypot(state.pose.x - prev_pose_.x, state.pose.y - prev_pose_.y);
      finish_travel_distance_ += step_dist;
      check_stop_after_finish(state);
    }
  }

  prev_pose_ = state.pose;
  prev_time_ = state.time;
  has_prev_pose_ = true;
  (void)dt;
}

void RaceControl::check_timing_lines(
    const Pose6Dof& prev, const Pose6Dof& curr, double prev_t, double curr_t, bool ranked) {
  const Vec2 a{prev.x, prev.y};
  const Vec2 b{curr.x, curr.y};

  for (const auto& line : track_.timing_lines) {
    double u = 0.0;
    if (!segment_intersection_t(a, b, line.p1, line.p2, u)) continue;
    const double cross_t = prev_t + u * (curr_t - prev_t);
    const Vec3 loc{a.x + u * (b.x - a.x), a.y + u * (b.y - a.y), 0.0};

    if (line.role == "start" && !start_crossed_) {
      start_crossed_ = true;
      current_lap_ = 1;
      run_start_time_ = cross_t;
      lap_start_time_ = cross_t;
      pending_events_.push_back(RaceEvent{cross_t, RaceEventType::Start, -1, 0.0, loc, line.name});
    } else if (line.role == "finish" && start_crossed_ && !waiting_for_stop_) {
      const double lap_t = cross_t - lap_start_time_;
      elapsed_time_ = cross_t - run_start_time_;
      current_lap_time_ = lap_t;

      LapResult lap{};
      lap.lap_number = current_lap_;
      lap.is_exploration_lap = (rules_.separate_exploration_lap && current_lap_ == 1);
      lap.lap_time = lap_t;
      lap.cones_hit = lap_cones_hit_;
      lap.off_course_count = lap_off_course_;
      lap.penalty_time = lap_penalty_time_;
      lap.valid = ranked;
      pending_laps_.push_back(lap);

      pending_events_.push_back(RaceEvent{cross_t, RaceEventType::LapComplete, -1, 0.0, loc, line.name});
      pending_events_.push_back(RaceEvent{cross_t, RaceEventType::Finish, -1, 0.0, loc, line.name});

      finish_cross_time_ = cross_t;
      finish_cross_pos_ = Vec2{loc.x, loc.y};
      finish_travel_distance_ = 0.0;

      if (rules_.stop_required) {
        waiting_for_stop_ = true;
      } else {
        stopped_cleanly_ = true;
        as_state_ = AsState::Finished;
        status_ = RaceStatus::Finished;
      }
    } else if (line.role == "start_finish") {
      if (!start_crossed_) {
        start_crossed_ = true;
        current_lap_ = 1;
        run_start_time_ = cross_t;
        lap_start_time_ = cross_t;
        pending_events_.push_back(RaceEvent{cross_t, RaceEventType::Start, -1, 0.0, loc, line.name});
      } else if (!waiting_for_stop_ && (cross_t - lap_start_time_) > 1.5) {
        const double lap_t = cross_t - lap_start_time_;
        LapResult lap{};
        lap.lap_number = current_lap_;
        lap.is_exploration_lap = (rules_.separate_exploration_lap && current_lap_ == 1);
        lap.lap_time = lap_t;
        lap.cones_hit = lap_cones_hit_;
        lap.off_course_count = lap_off_course_;
        lap.penalty_time = lap_penalty_time_;
        lap.valid = ranked;
        pending_laps_.push_back(lap);

        pending_events_.push_back(RaceEvent{cross_t, RaceEventType::LapComplete, -1, 0.0, loc, line.name});

        lap_cones_hit_ = 0;
        lap_off_course_ = 0;
        lap_penalty_time_ = 0.0;
        lap_start_time_ = cross_t;

        if (current_lap_ >= rules_.laps) {
          elapsed_time_ = cross_t - run_start_time_;
          finish_cross_time_ = cross_t;
          finish_cross_pos_ = Vec2{loc.x, loc.y};
          finish_travel_distance_ = 0.0;
          pending_events_.push_back(RaceEvent{cross_t, RaceEventType::Finish, -1, 0.0, loc, line.name});
          if (rules_.stop_required) {
            waiting_for_stop_ = true;
          } else {
            stopped_cleanly_ = true;
            as_state_ = AsState::Finished;
            status_ = RaceStatus::Finished;
          }
        } else {
          current_lap_++;
        }
      }
    }
  }
}

void RaceControl::check_cone_hits(const VehicleDynamicsState& state) {
  // Oriented car bounding box check in car body frame (base_link at rear axle).
  const double cos_y = std::cos(-state.pose.yaw);
  const double sin_y = std::sin(-state.pose.yaw);
  const double cos_w = std::cos(state.pose.yaw);
  const double sin_w = std::sin(state.pose.yaw);
  const double rear_overhang = 0.55;
  const double x_min = -rear_overhang;
  const double x_max = rules_.vehicle_length_m - rear_overhang;
  const double y_half = 0.5 * rules_.vehicle_width_m;

  for (auto& cone : cones_) {
    if (cone.dragged) continue;
    const double dx = cone.x - state.pose.x;
    const double dy = cone.y - state.pose.y;
    const double lx = dx * cos_y - dy * sin_y;
    const double ly = dx * sin_y + dy * cos_y;

    const double r = (cone.color == ConeColor::OrangeLarge) ? rules_.large_cone_radius_m
                                                            : rules_.small_cone_radius_m;
    const double cx = std::max(x_min, std::min(lx, x_max));
    const double cy = std::max(-y_half, std::min(ly, y_half));
    const double dist_sq = (lx - cx) * (lx - cx) + (ly - cy) * (ly - cy);
    if (dist_sq <= r * r) {
      const bool first_hit = !cone.knocked_over;
      if (first_hit) {
        cone.knocked_over = true;
        total_cones_hit_++;
        lap_cones_hit_++;
        total_penalty_time_ += rules_.cone_hit_penalty_s;
        lap_penalty_time_ += rules_.cone_hit_penalty_s;
      }

      // Direct front-nose / front-wing impact captures and drags the cone on the nose,
      // directly in front of a nose-mounted LiDAR (realistic FSG cone-on-nose occlusion).
      const bool nose_capture =
          (lx >= x_max - 0.65) && (std::abs(ly) <= 0.42) && (state.vx > 0.5);
      if (nose_capture && first_hit) {
        cone.dragged = true;
        cone.drag_local_x = std::max(1.88, std::min(x_max + 0.06, std::max(lx, 1.96)));
        cone.drag_local_y = std::max(-0.28, std::min(0.28, ly));
        cone.drag_local_z = 0.14;
        cone.pitch = 1.15;  // tilted back against the nosecone (~66 deg)
        cone.roll = 0.0;
        cone.yaw = state.pose.yaw;
        cone.vx = 0.0;
        cone.vy = 0.0;
        pending_events_.push_back(RaceEvent{
            state.time, RaceEventType::ConeHit, cone.id, rules_.cone_hit_penalty_s,
            Vec3{cone.x, cone.y, cone.z}, "cone_dragged_on_nose"});
      } else {
        // Side/wheel/secondary hit: tip cone onto asphalt and impart deterministic slide impulse
        const double side_sign = (ly >= 0.0) ? 1.0 : -1.0;
        const double v_fwd = std::max(0.5, state.vx * 0.65);
        const double v_lat = side_sign * (2.2 + 0.25 * std::abs(state.vx));
        cone.vx = v_fwd * cos_w - v_lat * sin_w;
        cone.vy = v_fwd * sin_w + v_lat * cos_w;
        cone.z = 0.08;
        cone.pitch = 1.48;  // lying flat on ground (~85 deg)
        cone.roll = 0.0;
        cone.yaw = std::atan2(cone.vy, cone.vx);
        // Nudge outside chassis overlap so cone visibly clears the bodywork
        const double push_ly = side_sign * (y_half + r + 0.08);
        if (std::abs(ly) < y_half + r) {
          cone.x = state.pose.x + lx * cos_w - push_ly * sin_w;
          cone.y = state.pose.y + lx * sin_w + push_ly * cos_w;
        }
        if (first_hit) {
          pending_events_.push_back(RaceEvent{
              state.time, RaceEventType::ConeHit, cone.id, rules_.cone_hit_penalty_s,
              Vec3{cone.x, cone.y, cone.z}, "cone_down_or_out"});
        }
      }
    }
  }
}

void RaceControl::update_cone_dynamics(const VehicleDynamicsState& state, double dt) {
  if (dt <= 0.0) return;
  const double cos_w = std::cos(state.pose.yaw);
  const double sin_w = std::sin(state.pose.yaw);
  const double ay_abs = std::abs(state.vx * state.yaw_rate);
  constexpr double kAsphaltSlideDecel = 6.5;  // rubber cone base on tarmac (mu ~ 0.66)

  for (auto& cone : cones_) {
    if (cone.dragged) {
      // High lateral cornering or coming to a stop/reverse shakes the wedged cone loose
      if (ay_abs > 5.5 || state.vx < 0.25) {
        cone.dragged = false;
        const double drop_side = (state.yaw_rate >= 0.0) ? -1.0 : 1.0;
        const double v_fwd = std::max(0.0, state.vx * 0.7);
        const double v_lat = drop_side * 1.6;
        cone.vx = v_fwd * cos_w - v_lat * sin_w;
        cone.vy = v_fwd * sin_w + v_lat * cos_w;
        cone.z = 0.08;
        cone.pitch = 1.48;
        cone.yaw = (std::hypot(cone.vx, cone.vy) > 0.1) ? std::atan2(cone.vy, cone.vx) : state.pose.yaw;
      } else {
        cone.x = state.pose.x + cone.drag_local_x * cos_w - cone.drag_local_y * sin_w;
        cone.y = state.pose.y + cone.drag_local_x * sin_w + cone.drag_local_y * cos_w;
        cone.z = state.pose.z + cone.drag_local_z;
        cone.yaw = state.pose.yaw;
      }
      continue;
    }

    if (cone.knocked_over) {
      const double speed = std::hypot(cone.vx, cone.vy);
      if (speed > 1e-3) {
        cone.x += cone.vx * dt;
        cone.y += cone.vy * dt;
        const double new_speed = std::max(0.0, speed - kAsphaltSlideDecel * dt);
        const double scale = new_speed / speed;
        cone.vx *= scale;
        cone.vy *= scale;
      } else {
        cone.vx = 0.0;
        cone.vy = 0.0;
      }
    }
  }
}

void RaceControl::check_obstacle_collisions(const VehicleDynamicsState& state) {
  if (track_.obstacles.empty()) return;
  const double rear_overhang = 0.55;
  const double car_hx = 0.5 * rules_.vehicle_length_m;
  const double car_hy = 0.5 * rules_.vehicle_width_m;
  const double center_offset_x = car_hx - rear_overhang;
  const double cw = std::cos(state.pose.yaw);
  const double sw = std::sin(state.pose.yaw);
  const double car_cx = state.pose.x + center_offset_x * cw;
  const double car_cy = state.pose.y + center_offset_x * sw;

  for (const auto& obs : track_.obstacles) {
    // Non-collidable LiDAR-visible clutter (e.g. non-track spare/stacked cones) and
    // overhead beams with z >= 1.3 m do not trigger rigid ObstacleCollision emergency stops.
    if (!obs.collidable || obs.z >= 1.3 || obs.length_x <= 0.0 || obs.width_y <= 0.0) continue;
    if (obb_overlap_2d(
            car_cx, car_cy, state.pose.yaw, car_hx, car_hy,
            obs.x, obs.y, obs.yaw, 0.5 * obs.length_x, 0.5 * obs.width_y)) {
      const std::string detail = "obstacle_collision:" + (obs.name.empty() ? obs.kind : obs.name);
      pending_events_.push_back(RaceEvent{
          state.time, RaceEventType::ObstacleCollision, obs.id, 0.0,
          Vec3{state.pose.x, state.pose.y, state.pose.z}, detail});
      trigger_emergency(state.time, detail);
      return;
    }
  }
}

bool RaceControl::point_outside_corridor(double x, double y) const {
  if (track_.centerline.size() < 2) return false;
  double min_d2 = std::numeric_limits<double>::max();
  for (size_t i = 0; i + 1 < track_.centerline.size(); ++i) {
    min_d2 = std::min(min_d2, point_segment_dist_sq(x, y, track_.centerline[i], track_.centerline[i + 1]));
  }
  if (track_.closed_loop) {
    min_d2 = std::min(
        min_d2, point_segment_dist_sq(x, y, track_.centerline.back(), track_.centerline.front()));
  }
  return min_d2 > (rules_.track_half_width_m * rules_.track_half_width_m);
}

void RaceControl::check_off_course(const VehicleDynamicsState& state) {
  if (track_.centerline.size() < 2) return;
  // FSG D9/D10: Off-course occurs when ALL FOUR wheels exit track boundaries.
  const double cos_y = std::cos(state.pose.yaw);
  const double sin_y = std::sin(state.pose.yaw);
  const double hw = 0.5 * rules_.track_width_m;
  const double wb = rules_.wheelbase_m;

  const std::array<Vec2, 4> local_wheels = {
      Vec2{wb, hw}, Vec2{wb, -hw}, Vec2{0.0, hw}, Vec2{0.0, -hw}};

  bool all_four_out = true;
  for (const auto& lw : local_wheels) {
    const double wx = state.pose.x + lw.x * cos_y - lw.y * sin_y;
    const double wy = state.pose.y + lw.x * sin_y + lw.y * cos_y;
    if (!point_outside_corridor(wx, wy)) {
      all_four_out = false;
      break;
    }
  }

  if (all_four_out && !currently_off_course_) {
    currently_off_course_ = true;
    total_off_course_++;
    lap_off_course_++;
    total_penalty_time_ += rules_.off_course_penalty_s;
    lap_penalty_time_ += rules_.off_course_penalty_s;
    pending_events_.push_back(RaceEvent{
        state.time, RaceEventType::OffCourse, -1, rules_.off_course_penalty_s,
        Vec3{state.pose.x, state.pose.y, 0.0}, "off_course_all_four_wheels"});
    if (rules_.off_course_is_dnf) {
      status_ = RaceStatus::Dnf;
      pending_events_.push_back(RaceEvent{
          state.time, RaceEventType::Dnf, -1, 0.0, Vec3{state.pose.x, state.pose.y, 0.0},
          "off_course_disqualification"});
    }
  } else if (!all_four_out) {
    currently_off_course_ = false;
  }
}

void RaceControl::check_stop_after_finish(const VehicleDynamicsState& state) {
  const double speed = std::hypot(state.vx, state.vy);
  const double since_finish = state.time - finish_cross_time_;

  if (finish_travel_distance_ > rules_.stop_max_distance_m || since_finish > rules_.stop_max_time_s) {
    stopped_cleanly_ = false;
    if (rules_.scoring.unsafe_stop_is_dq) {
      status_ = RaceStatus::Dnf;
      pending_events_.push_back(RaceEvent{
          state.time, RaceEventType::Dnf, -1, 0.0, Vec3{state.pose.x, state.pose.y, 0.0},
          "unsafe_stop_after_finish"});
    } else {
      as_state_ = AsState::Finished;
      status_ = RaceStatus::Finished;
    }
    return;
  }

  if (speed <= rules_.stop_max_speed_m_s) {
    stopped_cleanly_ = true;
    as_state_ = AsState::Finished;
    status_ = RaceStatus::Finished;
    pending_events_.push_back(RaceEvent{
        state.time, RaceEventType::AsStateChange, -1, 0.0, Vec3{state.pose.x, state.pose.y, 0.0},
        "stopped_cleanly_in_stop_zone"});
  }
}

double RaceControl::compute_progress(const Pose6Dof& pose) const {
  if (track_.centerline.size() < 2) return 0.0;
  double total_len = 0.0;
  double best_dist2 = std::numeric_limits<double>::max();
  double best_s = 0.0;
  for (size_t i = 0; i + 1 < track_.centerline.size(); ++i) {
    const auto& a = track_.centerline[i];
    const auto& b = track_.centerline[i + 1];
    const double seg_len = std::hypot(b.x - a.x, b.y - a.y);
    const double abx = b.x - a.x;
    const double aby = b.y - a.y;
    const double len2 = abx * abx + aby * aby;
    const double t = (len2 > 1e-12)
                         ? std::max(0.0, std::min(1.0, ((pose.x - a.x) * abx + (pose.y - a.y) * aby) / len2))
                         : 0.0;
    const double dx = pose.x - (a.x + t * abx);
    const double dy = pose.y - (a.y + t * aby);
    const double d2 = dx * dx + dy * dy;
    if (d2 < best_dist2) {
      best_dist2 = d2;
      best_s = total_len + t * seg_len;
    }
    total_len += seg_len;
  }
  return (total_len > 1e-6) ? std::max(0.0, std::min(1.0, best_s / total_len)) : 0.0;
}

double RaceControl::compute_discipline_score(
    const ScoringConfig& cfg,
    double corrected_time_s,
    uint32_t completed_laps,
    bool stopped_cleanly,
    bool finished_valid) {
  if (!finished_valid || corrected_time_s <= 0.0) return 0.0;
  if (!stopped_cleanly && cfg.unsafe_stop_is_dq) return 0.0;

  const double t_min = (cfg.reference_t_min_s > 0.0) ? cfg.reference_t_min_s : corrected_time_s;
  const double t_max = cfg.t_max_factor * t_min;
  const double p_min = cfg.p_min_ratio * cfg.max_points;

  double score = p_min;
  if (corrected_time_s < t_max) {
    const double ratio = std::max(0.0, std::min(1.0, (t_max - corrected_time_s) / (t_max - t_min)));
    if (cfg.formula == "linear") {
      score = (cfg.max_points - p_min) * ratio + p_min;
    } else {
      score = (cfg.max_points - p_min) * (ratio * ratio) + p_min;
    }
  }
  score += cfg.per_lap_bonus_points * static_cast<double>(completed_laps);
  if (!stopped_cleanly && !cfg.unsafe_stop_is_dq) {
    score = std::max(0.0, score - cfg.unsafe_stop_penalty_points);
  }
  return std::min(cfg.max_points, score);
}

RaceSummary RaceControl::summary() const {
  RaceSummary s{};
  s.status = status_;
  s.as_state = as_state_;
  s.ebs_state = ebs_state_;
  s.current_lap = current_lap_;
  s.total_laps = rules_.laps;
  s.elapsed_time = elapsed_time_;
  s.current_lap_time = current_lap_time_;
  s.cones_hit = total_cones_hit_;
  s.off_course_count = total_off_course_;
  s.penalty_time = total_penalty_time_;
  s.corrected_time = elapsed_time_ + total_penalty_time_;
  s.progress = progress_;
  s.stopped_cleanly = stopped_cleanly_;
  const bool finished_valid = (status_ == RaceStatus::Finished);
  s.score = compute_discipline_score(
      rules_.scoring, s.corrected_time, current_lap_, stopped_cleanly_, finished_valid);
  return s;
}

std::vector<RaceEvent> RaceControl::drain_events() {
  std::vector<RaceEvent> out;
  out.swap(pending_events_);
  return out;
}

std::vector<LapResult> RaceControl::drain_laps() {
  std::vector<LapResult> out;
  out.swap(pending_laps_);
  return out;
}

}  // namespace fsdw
