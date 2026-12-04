#include "fsdw_core/vehicle_model.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include "ocd_aerodynamics_models_cpp/default.hpp"
#include "ocd_drivetrain_fx_cpp/drivetrain_fx_model.hpp"
#include "ocd_steering_actuator_pt1_cpp/steering_actuator_pt1_model.hpp"
#include "ocd_tire_models_cpp/mf_simple.hpp"
#include "ocd_vehicle_dynamics_double_track_cpp/vehicle_dynamics_model.hpp"
#include "ocd_vehicle_model_cpp/vehicle_model.hpp"

namespace fsdw {

namespace {

using OcdDoubleTrackModel = tam::ocd::VehicleModel<
    tam::ocd::drivetrain::DrivetrainFxModel,
    tam::ocd::steering_actuator::PT1SteeringActuatorModel,
    tam::ocd::vehicle_dynamics::VehicleDynamicsDoubleTrackModel<
        tam::ocd::tire_models::MF_Simple,
        tam::ocd::aerodynamics::DefaultAerodynamicsModel>>;

double clamp(double v, double lo, double hi) {
  return std::max(lo, std::min(v, hi));
}

double wrap_angle(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

void set_if_exists(const tam::pmg::MgmtInterface::SharedPtr& pm, const std::string& key, double val) {
  if (pm->has_parameter(key)) {
    pm->set_value(key, val);
  }
}

}  // namespace

class OpenCarDynamicsModel final : public IVehicleModel {
 public:
  explicit OpenCarDynamicsModel(const VehicleParams& params) : p_(params) {
    configure_parameters();
    reset(Pose6Dof{});
  }

  void reset(const Pose6Dof& initial_pose) override {
    auto pm = model_.get_param_manager();
    const double cog_x = initial_pose.x + p_.lr_m * std::cos(initial_pose.yaw);
    const double cog_y = initial_pose.y + p_.lr_m * std::sin(initial_pose.yaw);
    set_if_exists(pm, "initial_state.vehicle_dynamics.x_m", cog_x);
    set_if_exists(pm, "initial_state.vehicle_dynamics.y_m", cog_y);
    set_if_exists(pm, "initial_state.vehicle_dynamics.z_m", initial_pose.z);
    set_if_exists(pm, "initial_state.vehicle_dynamics.psi_rad", initial_pose.yaw);
    set_if_exists(pm, "initial_state.vehicle_dynamics.v_x_mps", 0.0);
    set_if_exists(pm, "initial_state.vehicle_dynamics.v_y_mps", 0.0);
    set_if_exists(pm, "initial_state.vehicle_dynamics.psi_dot_radps", 0.0);
    set_if_exists(pm, "initial_state.steering_actuator.position_rad", 0.0);
    set_if_exists(pm, "initial_state.drivetrain.omega_FL_radps", 0.0);
    set_if_exists(pm, "initial_state.drivetrain.omega_FR_radps", 0.0);
    set_if_exists(pm, "initial_state.drivetrain.omega_rear_axle_radps", 0.0);
    set_if_exists(pm, "initial_state.drivetrain.omega_diff_rear_radps", 0.0);

    model_.reset();
    sim_time_ = 0.0;
    state_ = VehicleDynamicsState{};
    state_.pose = initial_pose;
  }

  VehicleDynamicsState step(const ControlCommand& cmd, double dt) override {
    auto pm = model_.get_param_manager();
    if (std::abs(dt - last_dt_) > 1e-9) {
      set_if_exists(pm, "integration_step_size_s", dt);
      last_dt_ = dt;
    }

    const double steer_cmd = clamp(cmd.steering_angle, -p_.max_steering_angle_rad, p_.max_steering_angle_rad);
    tam::ocd::steering_actuator::PT1::DriverInput steer_in{};
    steer_in.steering_angle_rad = steer_cmd;
    model_.set_steering_input(steer_in);

    double fx_cmd = 0.0;
    if (cmd.longitudinal_mode == LongitudinalMode::Acceleration) {
      const double a_cmd = clamp(cmd.acceleration, -p_.max_decel_m_s2, p_.max_accel_m_s2);
      fx_cmd = p_.mass_kg * a_cmd;
    } else {
      const double drive_t = clamp(cmd.drive_torque, -p_.max_drive_torque_nm, p_.max_drive_torque_nm);
      const double brake_f = clamp(cmd.brake, 0.0, 1.0) * p_.mass_kg * p_.max_decel_m_s2;
      fx_cmd = (drive_t / p_.wheel_radius_m) - brake_f;
    }

    // Prevent backward rolling when braking at standstill
    if (state_.vx <= 0.05 && fx_cmd < 0.0) {
      fx_cmd = 0.0;
    }
    if (state_.vx >= p_.max_speed_m_s && fx_cmd > 0.0) {
      fx_cmd = 0.0;
    }

    // RWD rear-axle traction control: keep rear slip realistic (~12%) while preserving
    // genuine RWD dynamics (front wheels roll freely, rear axle driven through LSD).
    if (fx_cmd > 0.0) {
      const double inv_r = 1.0 / std::max(0.05, p_.wheel_radius_m);
      const double w_free = std::max(0.0, state_.vx) * inv_r;
      const double w_rear_max = std::max(state_.wheels.rl_rad_s, state_.wheels.rr_rad_s);
      const double w_cap = std::max(w_free * 1.15, w_free + 4.0);
      const double w_soft = std::max(w_free * 1.08, w_free + 2.0);
      if (w_rear_max >= w_cap) {
        fx_cmd = 0.0;
      } else if (w_rear_max > w_soft && w_cap > w_soft) {
        fx_cmd *= clamp((w_cap - w_rear_max) / (w_cap - w_soft), 0.0, 1.0);
      }
    }

    model_.set_drivetrain_input(fx_cmd);
    model_.step();
    sim_time_ += dt;

    const auto out = model_.get_vehicle_model_output();
    const auto& vd = out.vehicle_dynamics_output;

    const double yaw = wrap_angle(vd.orientation_rad.z);
    // Transform CoG world position to rear-axle base_link
    state_.time = sim_time_;
    state_.pose.x = vd.position_m.x - p_.lr_m * std::cos(yaw);
    state_.pose.y = vd.position_m.y - p_.lr_m * std::sin(yaw);
    state_.pose.z = vd.position_m.z;
    state_.pose.roll = vd.orientation_rad.x;
    state_.pose.pitch = vd.orientation_rad.y;
    state_.pose.yaw = yaw;

    // Velocity and acceleration in vehicle body frame
    state_.vx = vd.velocity_mps.x;
    state_.vy = vd.velocity_mps.y;
    state_.roll_rate = vd.angular_velocity_radps.x;
    state_.pitch_rate = vd.angular_velocity_radps.y;
    state_.yaw_rate = vd.angular_velocity_radps.z;
    state_.ax = vd.acceleration_mps2.x;
    state_.ay = vd.acceleration_mps2.y;
    state_.az = vd.acceleration_mps2.z;

    state_.wheels.fl_rad_s = out.wheel_speeds_radps.front_left;
    state_.wheels.fr_rad_s = out.wheel_speeds_radps.front_right;
    state_.wheels.rl_rad_s = out.wheel_speeds_radps.rear_left;
    state_.wheels.rr_rad_s = out.wheel_speeds_radps.rear_right;
    state_.wheels.steering_angle =
        0.5 * (out.steering_angle_per_wheel_rad.front_left + out.steering_angle_per_wheel_rad.front_right);
    state_.wheels.motor_torque = fx_cmd * p_.wheel_radius_m;

    return state_;
  }

  const VehicleDynamicsState& state() const override { return state_; }
  std::string backend_name() const override { return "open-car-dynamics"; }

 private:
  void configure_parameters() {
    auto pm = model_.get_param_manager();
    set_if_exists(pm, "integration_step_size_s", 0.001);

    // Formula Student single-seater parameters mapped from VehicleParams
    set_if_exists(pm, "vehicle_dynamics_double_track.mass_vehicle_kg", p_.mass_kg);
    set_if_exists(pm, "vehicle_dynamics_double_track.mass_wheel_kg.front", 8.0);
    set_if_exists(pm, "vehicle_dynamics_double_track.mass_wheel_kg.rear", 8.0);
    set_if_exists(pm, "vehicle_dynamics_double_track.wheelbase_m", p_.wheelbase_m);
    set_if_exists(pm, "vehicle_dynamics_double_track.cog.distance_from_front_axle_m", p_.lf_m);
    set_if_exists(pm, "vehicle_dynamics_double_track.cog.height_m", p_.cog_height_m);
    set_if_exists(pm, "vehicle_dynamics_double_track.track_width_m.front", p_.track_width_m);
    set_if_exists(pm, "vehicle_dynamics_double_track.track_width_m.rear", p_.track_width_m);
    set_if_exists(pm, "vehicle_dynamics_double_track.moment_of_inertia_kgpm2.x", 35.0);
    set_if_exists(pm, "vehicle_dynamics_double_track.moment_of_inertia_kgpm2.y", 95.0);
    set_if_exists(pm, "vehicle_dynamics_double_track.moment_of_inertia_kgpm2.z", p_.iz_kg_m2);

    // FS suspension stiffness & damping (scaled for ~210 kg car)
    set_if_exists(pm, "vehicle_dynamics_double_track.suspension.vehicle_spring_stiffness_Npm.front", 42000.0);
    set_if_exists(pm, "vehicle_dynamics_double_track.suspension.vehicle_spring_stiffness_Npm.rear", 45000.0);
    set_if_exists(pm, "vehicle_dynamics_double_track.suspension.vehicle_damper_coefficient_Nspm.front", 2200.0);
    set_if_exists(pm, "vehicle_dynamics_double_track.suspension.vehicle_damper_coefficient_Nspm.rear", 2400.0);
    set_if_exists(pm, "vehicle_dynamics_double_track.suspension.antirollbar_virtual_spring_stiffness_Npm.front", 6000.0);
    set_if_exists(pm, "vehicle_dynamics_double_track.suspension.antirollbar_virtual_spring_stiffness_Npm.rear", 4000.0);
    set_if_exists(pm, "vehicle_dynamics_double_track.suspension.pitch_center_height_m.accel", 0.10);
    set_if_exists(pm, "vehicle_dynamics_double_track.suspension.pitch_center_height_m.decel", 0.10);
    set_if_exists(pm, "vehicle_dynamics_double_track.suspension.roll_center_height_m", 0.08);

    // Aero & tyres
    set_if_exists(pm, "vehicle_dynamics_double_track.aerodynamics.A_m2", 1.0);
    set_if_exists(pm, "vehicle_dynamics_double_track.aerodynamics.air_density_kgpm3", p_.air_density);
    set_if_exists(pm, "vehicle_dynamics_double_track.aerodynamics.c_d", p_.drag_coeff_area);
    set_if_exists(pm, "vehicle_dynamics_double_track.aerodynamics.c_l", -p_.downforce_coeff_area);
    set_if_exists(pm, "vehicle_dynamics_double_track.tire.rolling_radius_m.front", p_.wheel_radius_m);
    set_if_exists(pm, "vehicle_dynamics_double_track.tire.rolling_radius_m.rear", p_.wheel_radius_m);
    set_if_exists(pm, "vehicle_dynamics_double_track.tire.rolling_resistance_coefficient", p_.rolling_resistance);
    set_if_exists(pm, "vehicle_dynamics_double_track.tire.spring_stiffness_Npm.front", 110000.0);
    set_if_exists(pm, "vehicle_dynamics_double_track.tire.spring_stiffness_Npm.rear", 110000.0);

    for (const char* corner : {"front_left", "front_right", "rear_left", "rear_right"}) {
      const std::string base = std::string("vehicle_dynamics_double_track.z.tire_model.") + corner;
      set_if_exists(pm, base + ".lateral.B", p_.pacejka_b);
      set_if_exists(pm, base + ".lateral.C", p_.pacejka_c);
      set_if_exists(pm, base + ".lateral.D", p_.pacejka_d);
      set_if_exists(pm, base + ".lateral.E", p_.pacejka_e);
      set_if_exists(pm, base + ".longitudinal.B", 16.0);
      set_if_exists(pm, base + ".longitudinal.C", 1.9);
      set_if_exists(pm, base + ".longitudinal.D", p_.pacejka_d);
      set_if_exists(pm, base + ".longitudinal.E", 0.5);
    }

    // Drivetrain & steering actuator (RWD with limited-slip differential)
    set_if_exists(pm, "drivetrain.wheel_radius_m", p_.wheel_radius_m);
    set_if_exists(pm, "drivetrain.I_wheel_front_kgm2", 0.25);
    set_if_exists(pm, "drivetrain.I_wheel_rear_kgm2", 0.30);
    set_if_exists(pm, "drivetrain.brake_bias_front", 0.65);
    set_if_exists(pm, "drivetrain.transmission_ratio", 3.5);
    set_if_exists(pm, "drivetrain.LSD_preload", 15.0);
    set_if_exists(pm, "drivetrain.LSD_lock_drive", 0.45);
    set_if_exists(pm, "drivetrain.LSD_lock_coast", 0.25);
    set_if_exists(pm, "steering_actuator.T_PT1", 0.03);
    set_if_exists(pm, "steering_actuator.angle_max_rad", p_.max_steering_angle_rad);
    set_if_exists(pm, "steering_actuator.angle_rate_max_radps", p_.max_steering_rate_rad_s);
  }

  VehicleParams p_;
  OcdDoubleTrackModel model_;
  VehicleDynamicsState state_{};
  double sim_time_{0.0};
  double last_dt_{0.001};
};

std::unique_ptr<IVehicleModel> create_ocd_vehicle_model(const VehicleParams& params) {
  return std::make_unique<OpenCarDynamicsModel>(params);
}

}  // namespace fsdw
