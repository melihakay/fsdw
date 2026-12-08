#pragma once

#include "fsdw_core/types.hpp"

#include <memory>
#include <string>
#include <vector>

namespace fsdw {

struct VehicleParams {
  double mass_kg{210.0};
  double iz_kg_m2{110.0};
  double wheelbase_m{1.55};
  double lf_m{0.80};              // CoG to front axle (m)
  double lr_m{0.75};              // CoG to rear axle (m)
  double track_width_m{1.22};
  double cog_height_m{0.28};
  double wheel_radius_m{0.203};
  double length_m{2.90};
  double width_m{1.40};

  // Aero & rolling resistance
  double drag_coeff_area{1.15};   // Cd * A (m^2)
  double downforce_coeff_area{2.6};  // Cl * A (m^2)
  double air_density{1.225};
  double rolling_resistance{0.015};

  // Pacejka Magic Formula (simplified MF5.2 lateral params)
  double pacejka_b{10.5};
  double pacejka_c{1.65};
  double pacejka_d{1.35};         // peak lateral friction mu
  double pacejka_e{-0.2};

  // Suspension quasi-static pitch/roll stiffness
  double pitch_stiffness_rad_per_g{0.015};
  double roll_stiffness_rad_per_g{0.025};

  // Actuation limits & delays
  double max_steering_angle_rad{0.45};
  double max_steering_rate_rad_s{2.5};
  double max_accel_m_s2{12.0};
  double max_decel_m_s2{18.0};
  double max_drive_torque_nm{600.0};
  double max_speed_m_s{33.0};
};

// Mirrors PacSim's IVehicleModel contract so TUMFTM Open-Car-Dynamics,
// Chrono::Vehicle, or custom team adapters drop behind one interface.
class IVehicleModel {
 public:
  virtual ~IVehicleModel() = default;

  virtual void reset(const Pose6Dof& initial_pose) = 0;
  virtual VehicleDynamicsState step(const ControlCommand& cmd, double dt) = 0;
  virtual const VehicleDynamicsState& state() const = 0;
  virtual std::string backend_name() const = 0;
};

// Built-in FS single-track dynamic model with Pacejka MF tyres, aero,
// quasi-static pitch/roll, and 4-wheel angular speeds (< 2 us per 1 kHz step).
class SingleTrackMFModel final : public IVehicleModel {
 public:
  explicit SingleTrackMFModel(const VehicleParams& params);

  void reset(const Pose6Dof& initial_pose) override;
  VehicleDynamicsState step(const ControlCommand& cmd, double dt) override;
  const VehicleDynamicsState& state() const override { return state_; }
  std::string backend_name() const override { return "single-track-mf"; }

 private:
  VehicleParams p_;
  VehicleDynamicsState state_{};
  double current_steer_{0.0};
  double current_torque_{0.0};
};

std::unique_ptr<IVehicleModel> create_vehicle_model(
    const std::string& backend,
    const VehicleParams& params);

std::vector<std::string> available_dynamics_backends();

#ifdef FSDW_ENABLE_OCD
std::unique_ptr<IVehicleModel> create_ocd_vehicle_model(const VehicleParams& params);
#endif

#ifdef FSDW_ENABLE_CHRONO
std::unique_ptr<IVehicleModel> create_chrono_vehicle_model(const VehicleParams& params);
#endif

}  // namespace fsdw
