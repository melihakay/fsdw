#include "fsdw_core/vehicle_model.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace fsdw {

namespace {
constexpr double kGravity = 9.80665;

double clamp(double v, double lo, double hi) {
  return std::max(lo, std::min(v, hi));
}

double wrap_angle(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

double pacejka_lateral(double alpha, double fz, const VehicleParams& p) {
  if (fz <= 1.0) return 0.0;
  const double bx = p.pacejka_b * alpha;
  const double inner = bx - p.pacejka_e * (bx - std::atan(bx));
  return fz * p.pacejka_d * std::sin(p.pacejka_c * std::atan(inner));
}
}  // namespace

SingleTrackMFModel::SingleTrackMFModel(const VehicleParams& params) : p_(params) {
  reset(Pose6Dof{});
}

void SingleTrackMFModel::reset(const Pose6Dof& initial_pose) {
  state_ = VehicleDynamicsState{};
  state_.pose = initial_pose;
  current_steer_ = 0.0;
  current_torque_ = 0.0;
}

VehicleDynamicsState SingleTrackMFModel::step(const ControlCommand& cmd, double dt) {
  // 1. Steering rate and angle limits
  const double target_steer = clamp(cmd.steering_angle, -p_.max_steering_angle_rad, p_.max_steering_angle_rad);
  const double max_rate = (cmd.steering_angle_velocity > 0.0)
                              ? std::min(cmd.steering_angle_velocity, p_.max_steering_rate_rad_s)
                              : p_.max_steering_rate_rad_s;
  const double max_delta = max_rate * dt;
  current_steer_ += clamp(target_steer - current_steer_, -max_delta, max_delta);

  // 2. Longitudinal force command (acceleration or torque+brake mode)
  const double v_sq = state_.vx * state_.vx;
  const double f_drag = 0.5 * p_.air_density * p_.drag_coeff_area * v_sq;
  const double f_down = 0.5 * p_.air_density * p_.downforce_coeff_area * v_sq;
  const double fz_total = p_.mass_kg * kGravity + f_down;
  const double f_roll = (std::abs(state_.vx) > 0.01) ? (p_.rolling_resistance * fz_total * (state_.vx > 0.0 ? 1.0 : -1.0)) : 0.0;

  double fx_cmd = 0.0;
  if (cmd.longitudinal_mode == LongitudinalMode::Acceleration) {
    const double a_cmd = clamp(cmd.acceleration, -p_.max_decel_m_s2, p_.max_accel_m_s2);
    fx_cmd = p_.mass_kg * a_cmd;
    current_torque_ = clamp(fx_cmd * p_.wheel_radius_m, -p_.max_drive_torque_nm, p_.max_drive_torque_nm);
  } else {
    const double drive_t = clamp(cmd.drive_torque, -p_.max_drive_torque_nm, p_.max_drive_torque_nm);
    const double brake_frac = clamp(cmd.brake, 0.0, 1.0);
    const double f_drive = drive_t / p_.wheel_radius_m;
    const double f_brake = brake_frac * p_.mass_kg * p_.max_decel_m_s2;
    if (state_.vx > 0.02) {
      fx_cmd = f_drive - f_brake;
    } else if (state_.vx < -0.02) {
      fx_cmd = f_drive + f_brake;
    } else {
      fx_cmd = std::max(0.0, f_drive - f_brake);
    }
    current_torque_ = drive_t;
  }

  // Clamp longitudinal force by tyre friction circle and speed ceiling
  const double fx_limit = p_.pacejka_d * fz_total;
  double fx_net = clamp(fx_cmd, -fx_limit, fx_limit) - f_drag - f_roll;
  if (state_.vx >= p_.max_speed_m_s && fx_net > 0.0) {
    fx_net = 0.0;
  }

  // 3. Kinematic-to-dynamic single-track blending below 1.5 m/s to avoid slip singularity
  const double vx = state_.vx;
  const double vy = state_.vy;
  const double r = state_.yaw_rate;

  double ax = fx_net / p_.mass_kg;
  double ay = 0.0;
  double r_dot = 0.0;
  double new_vx = vx + ax * dt;
  double new_vy = vy;
  double new_r = r;

  // Prevent reverse creep when braking to a stop
  if (vx >= 0.0 && new_vx < 0.0 && cmd.acceleration <= 0.0) {
    new_vx = 0.0;
    ax = (new_vx - vx) / dt;
  }

  const double v_blend = std::abs(new_vx);
  if (v_blend < 1.5) {
    // Kinematic bicycle model (exact at low speed)
    const double tan_d = std::tan(current_steer_);
    const double beta = std::atan((p_.lr_m / p_.wheelbase_m) * tan_d);
    const double v_kin = new_vx;
    new_r = (v_kin / p_.wheelbase_m) * std::cos(beta) * tan_d;
    new_vy = v_kin * std::tan(beta);
    ay = new_vx * new_r;
  } else {
    // Dynamic single-track with Pacejka MF lateral forces
    const double fz_f = fz_total * (p_.lr_m / p_.wheelbase_m) -
                        p_.mass_kg * ax * (p_.cog_height_m / p_.wheelbase_m);
    const double fz_r = fz_total * (p_.lf_m / p_.wheelbase_m) +
                        p_.mass_kg * ax * (p_.cog_height_m / p_.wheelbase_m);

    const double vx_safe = std::max(std::abs(vx), 1.5);
    const double alpha_f = current_steer_ - std::atan2(vy + p_.lf_m * r, vx_safe);
    const double alpha_r = -std::atan2(vy - p_.lr_m * r, vx_safe);

    const double fy_f = pacejka_lateral(alpha_f, std::max(0.0, fz_f), p_);
    const double fy_r = pacejka_lateral(alpha_r, std::max(0.0, fz_r), p_);

    const double cos_d = std::cos(current_steer_);
    const double sin_d = std::sin(current_steer_);

    const double vx_dot = (fx_net - fy_f * sin_d) / p_.mass_kg + vy * r;
    const double vy_dot = (fy_f * cos_d + fy_r) / p_.mass_kg - vx * r;
    r_dot = (p_.lf_m * fy_f * cos_d - p_.lr_m * fy_r) / p_.iz_kg_m2;

    new_vx = vx + vx_dot * dt;
    if (vx >= 0.0 && new_vx < 0.0 && cmd.acceleration <= 0.0) {
      new_vx = 0.0;
    }
    new_vy = vy + vy_dot * dt;
    new_r = r + r_dot * dt;

    ax = (fx_net - fy_f * sin_d) / p_.mass_kg;
    ay = (fy_f * cos_d + fy_r) / p_.mass_kg;
  }

  // 4. Integrate world pose (rear-axle center base_link; CoG is lr_m ahead)
  const double cos_yaw = std::cos(state_.pose.yaw);
  const double sin_yaw = std::sin(state_.pose.yaw);
  const double world_vx = new_vx * cos_yaw - new_vy * sin_yaw;
  const double world_vy = new_vx * sin_yaw + new_vy * cos_yaw;

  state_.pose.x += world_vx * dt;
  state_.pose.y += world_vy * dt;
  state_.pose.yaw = wrap_angle(state_.pose.yaw + new_r * dt);

  // Quasi-static body pitch & roll (design doc: horizon is never artificially flat)
  const double target_pitch = -p_.pitch_stiffness_rad_per_g * (ax / kGravity);
  const double target_roll = p_.roll_stiffness_rad_per_g * (ay / kGravity);
  const double tau_body = 0.08;
  const double alpha_body = clamp(dt / tau_body, 0.0, 1.0);
  const double prev_pitch = state_.pose.pitch;
  const double prev_roll = state_.pose.roll;
  state_.pose.pitch += alpha_body * (target_pitch - state_.pose.pitch);
  state_.pose.roll += alpha_body * (target_roll - state_.pose.roll);
  state_.pitch_rate = (state_.pose.pitch - prev_pitch) / dt;
  state_.roll_rate = (state_.pose.roll - prev_roll) / dt;

  // 5. Update velocities, accelerations, and 4-wheel angular speeds
  state_.time += dt;
  state_.vx = new_vx;
  state_.vy = new_vy;
  state_.yaw_rate = new_r;
  state_.ax = ax;
  state_.ay = ay;
  state_.az = 0.0;

  const double half_tw = 0.5 * p_.track_width_m;
  const double inv_r = 1.0 / p_.wheel_radius_m;
  state_.wheels.fl_rad_s = (new_vx - half_tw * new_r) * inv_r;
  state_.wheels.fr_rad_s = (new_vx + half_tw * new_r) * inv_r;
  state_.wheels.rl_rad_s = (new_vx - half_tw * new_r) * inv_r;
  state_.wheels.rr_rad_s = (new_vx + half_tw * new_r) * inv_r;
  state_.wheels.steering_angle = current_steer_;
  state_.wheels.motor_torque = current_torque_;

  return state_;
}

std::unique_ptr<IVehicleModel> create_vehicle_model(
    const std::string& backend,
    const VehicleParams& params) {
  if (backend == "chrono-vehicle") {
#ifdef FSDW_ENABLE_CHRONO
    return create_chrono_vehicle_model(params);
#else
    throw std::invalid_argument(
        "Dynamics backend 'chrono-vehicle' is not enabled in this build. "
        "Run third_party/fetch_chrono.sh and rebuild core with Project Chrono.");
#endif
  }
  if (backend == "open-car-dynamics") {
#ifdef FSDW_ENABLE_OCD
    return create_ocd_vehicle_model(params);
#else
    return std::make_unique<SingleTrackMFModel>(params);
#endif
  }
  if (backend == "single-track-mf") {
    return std::make_unique<SingleTrackMFModel>(params);
  }
  throw std::invalid_argument("Unsupported dynamics backend: " + backend);
}

std::vector<std::string> available_dynamics_backends() {
  std::vector<std::string> out{"single-track-mf"};
#ifdef FSDW_ENABLE_OCD
  out.push_back("open-car-dynamics");
#endif
#ifdef FSDW_ENABLE_CHRONO
  out.push_back("chrono-vehicle");
#endif
  return out;
}

}  // namespace fsdw
