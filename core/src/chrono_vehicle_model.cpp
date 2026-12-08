#include "fsdw_core/vehicle_model.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "chrono/core/ChQuaternion.h"
#include "chrono/core/ChVector3.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_vehicle/ChSubsysDefs.h"
#include "chrono_vehicle/chassis/ChRigidChassis.h"
#include "chrono_vehicle/powertrain/ChAutomaticTransmissionSimpleMap.h"
#include "chrono_vehicle/powertrain/ChEngineSimpleMap.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/terrain/FlatTerrain.h"
#include "chrono_vehicle/wheeled_vehicle/ChWheel.h"
#include "chrono_vehicle/wheeled_vehicle/ChWheeledVehicle.h"
#include "chrono_vehicle/wheeled_vehicle/antirollbar/ChAntirollBarRSD.h"
#include "chrono_vehicle/wheeled_vehicle/brake/ChBrakeSimple.h"
#include "chrono_vehicle/wheeled_vehicle/driveline/ChSimpleDriveline.h"
#include "chrono_vehicle/wheeled_vehicle/steering/ChRackPinion.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChDoubleWishbone.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ChTMeasyTire.h"

namespace fsdw {

namespace {

using namespace chrono;
using namespace chrono::vehicle;

constexpr double kGravity = 9.81;
constexpr double kGearRatio = 3.5;
constexpr double kRefDryMu = 1.35;
constexpr double kSteerArmLen = 0.10;
constexpr double kPinionRadius = 0.025;

// Unsprung mass per corner (spindle + upright + UCA + LCA + wheel + tire): ~7.5 kg -> 30 kg total.
constexpr double kSpindleMass = 0.80;
constexpr double kUprightMass = 1.10;
constexpr double kUCAMass = 0.65;
constexpr double kLCAMass = 0.95;
constexpr double kWheelMass = 2.20;
constexpr double kTireMass = 1.80;
constexpr double kCornerUnsprungMass =
    kSpindleMass + kUprightMass + kUCAMass + kLCAMass + kWheelMass + kTireMass;

double clamp(double v, double lo, double hi) {
  return std::max(lo, std::min(v, hi));
}

double wrap_angle(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

void quat_to_rpy(const ChQuaternion<>& q, double& roll, double& pitch, double& yaw) {
  const double qw = q.e0();
  const double qx = q.e1();
  const double qy = q.e2();
  const double qz = q.e3();

  const double sinr_cosp = 2.0 * (qw * qx + qy * qz);
  const double cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy);
  roll = std::atan2(sinr_cosp, cosr_cosp);

  const double sinp = clamp(2.0 * (qw * qy - qz * qx), -1.0, 1.0);
  pitch = std::asin(sinp);

  const double siny_cosp = 2.0 * (qw * qz + qx * qy);
  const double cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
  yaw = std::atan2(siny_cosp, cosy_cosp);
}

// -----------------------------------------------------------------------------
// Aerodynamic drag + downforce load acting on the Formula Student chassis.
// -----------------------------------------------------------------------------
class FsAeroForce final : public ChChassis::ExternalForceTorque {
 public:
  explicit FsAeroForce(const VehicleParams& params)
      : ChChassis::ExternalForceTorque("FsAero"), p_(params) {}

  void Update(double /*time*/,
              const ChChassis& chassis,
              ChVector3d& force,
              ChVector3d& point,
              ChVector3d& torque) override {
    const ChVector3d cog_loc(p_.lr_m, 0.0, p_.cog_height_m - p_.wheel_radius_m);
    const ChVector3d v_abs = chassis.GetPointVelocity(cog_loc);
    const ChVector3d v_loc =
        chassis.GetBody()->GetFrameRefToAbs().TransformDirectionParentToLocal(v_abs);
    const double vx = v_loc.x();
    const double q_dyn = 0.5 * p_.air_density * vx * std::abs(vx);
    const double drag_x = -q_dyn * p_.drag_coeff_area;
    const double downforce_z = -0.5 * p_.air_density * vx * vx * p_.downforce_coeff_area;

    force = ChVector3d(drag_x, 0.0, downforce_z);
    point = cog_loc;
    torque = ChVector3d(0.0, 0.0, 0.0);
  }

 private:
  VehicleParams p_;
};

// -----------------------------------------------------------------------------
// Formula Student rigid monocoque chassis (origin at rear-axle center, z = wheel_radius).
// -----------------------------------------------------------------------------
class FsChassis final : public ChRigidChassis {
 public:
  explicit FsChassis(const VehicleParams& p)
      : ChRigidChassis("FsChassis", false),
        sprung_mass_(std::max(80.0, p.mass_kg - 4.0 * kCornerUnsprungMass)),
        com_loc_(p.lr_m, 0.0, p.cog_height_m - p.wheel_radius_m),
        driver_csys_(ChVector3d(p.lr_m - 0.15, 0.0, 0.25), QUNIT) {
    // Subtract approximate unsprung inertia contribution from total Iz.
    const double half_tw = 0.5 * p.track_width_m;
    const double unsprung_iz =
        2.0 * kCornerUnsprungMass * (p.lf_m * p.lf_m + p.lr_m * p.lr_m + 2.0 * half_tw * half_tw);
    const double iz = std::max(30.0, p.iz_kg_m2 - unsprung_iz);
    const double ix = std::max(15.0, 0.32 * iz);
    const double iy = std::max(28.0, 0.85 * iz);
    inertia_.setZero();
    inertia_(0, 0) = ix;
    inertia_(1, 1) = iy;
    inertia_(2, 2) = iz;
  }

  const ChVector3d GetLocalPosRearConnector() const override { return ChVector3d(-0.4, 0.0, 0.0); }
  ChCoordsys<> GetLocalDriverCoordsys() const override { return driver_csys_; }

 protected:
  double GetBodyMass() const override { return sprung_mass_; }
  ChMatrix33<> GetBodyInertia() const override { return inertia_; }
  ChFrame<> GetBodyCOMFrame() const override { return ChFrame<>(com_loc_, QUNIT); }

 private:
  double sprung_mass_;
  ChVector3d com_loc_;
  ChCoordsys<> driver_csys_;
  ChMatrix33<> inertia_;
};

// -----------------------------------------------------------------------------
// Formula Student multi-body double-wishbone suspension (front or rear).
// -----------------------------------------------------------------------------
class FsDoubleWishbone final : public ChDoubleWishbone {
 public:
  FsDoubleWishbone(const std::string& name,
                   const VehicleParams& p,
                   bool is_front,
                   double wheel_rate_npm,
                   double wheel_damping_nspm)
      : ChDoubleWishbone(name), p_(p), is_front_(is_front) {
    const double ht = std::max(0.45, 0.5 * p_.track_width_m);
    const double y_lca_in = std::min(0.20, ht * 0.35);
    const double y_lca_out = ht - 0.055;
    const double y_spring_a = y_lca_in + 0.72 * (y_lca_out - y_lca_in);
    const ChVector3d spring_c(0.0, y_lca_in + 0.07, 0.20);
    const ChVector3d spring_a(0.0, y_spring_a, -0.097);

    const ChVector3d diff = spring_c - spring_a;
    spring_rest_len_ = diff.Length();
    const double cos_angle = std::abs(diff.z()) / std::max(1e-4, spring_rest_len_);
    const double motion_ratio = 0.72 * cos_angle;

    const double k_spring = wheel_rate_npm / (motion_ratio * motion_ratio);
    const double c_shock = wheel_damping_nspm / (motion_ratio * motion_ratio);

    // Exact static preload so chassis initializes level at equilibrium ride height.
    const double sprung_mass = std::max(80.0, p_.mass_kg - 4.0 * kCornerUnsprungMass);
    const double axle_frac =
        is_front_ ? (p_.lr_m / std::max(0.5, p_.wheelbase_m))
                  : (p_.lf_m / std::max(0.5, p_.wheelbase_m));
    const double corner_sprung_load = 0.5 * axle_frac * sprung_mass * kGravity;
    const double preload = corner_sprung_load / std::max(0.1, motion_ratio);

    auto spring_cb = chrono_types::make_shared<LinearSpringForce>(k_spring, preload);
    spring_cb->enable_stops(spring_rest_len_ - 0.035, spring_rest_len_ + 0.035);
    spring_cb->set_stops(3.0 * k_spring, 3.0 * k_spring);
    spring_cb_ = spring_cb;
    shock_cb_ = chrono_types::make_shared<LinearDamperForce>(c_shock);
  }

  const ChVector3d getLocation(PointId which) override {
    const double ht = std::max(0.45, 0.5 * p_.track_width_m);
    const double y_uca_in = std::min(0.24, ht * 0.40);
    const double y_uca_out = ht - 0.075;
    const double y_lca_in = std::min(0.20, ht * 0.35);
    const double y_lca_out = ht - 0.055;
    const double y_spring_a = y_lca_in + 0.72 * (y_lca_out - y_lca_in);
    const double y_spring_c = y_lca_in + 0.07;

    switch (which) {
      case SPINDLE:
        return ChVector3d(0.0, ht, 0.0);
      case UPRIGHT:
        return ChVector3d(0.0, ht - 0.045, 0.0);
      case UCA_F:
        return ChVector3d(0.14, y_uca_in, 0.10);
      case UCA_B:
        return ChVector3d(-0.14, y_uca_in, 0.10);
      case UCA_U:
        return ChVector3d(0.0, y_uca_out, 0.11);
      case UCA_CM:
        return ChVector3d(0.0, 0.5 * (y_uca_in + y_uca_out), 0.105);
      case LCA_F:
        return ChVector3d(0.18, y_lca_in, -0.09);
      case LCA_B:
        return ChVector3d(-0.18, y_lca_in, -0.09);
      case LCA_U:
        return ChVector3d(0.0, y_lca_out, -0.10);
      case LCA_CM:
        return ChVector3d(0.0, 0.5 * (y_lca_in + y_lca_out), -0.095);
      case SHOCK_C:
      case SPRING_C:
        return ChVector3d(0.0, y_spring_c, 0.20);
      case SHOCK_A:
      case SPRING_A:
        return ChVector3d(0.0, y_spring_a, -0.097);
      case TIEROD_C:
        return ChVector3d(-0.12, y_lca_in + 0.02, -0.02);
      case TIEROD_U:
        return ChVector3d(-kSteerArmLen, ht - 0.065, -0.02);
      default:
        return ChVector3d(0.0, 0.0, 0.0);
    }
  }

  double getCamberAngle() const override { return is_front_ ? -0.025 : -0.018; }  // ~-1.4 deg F, -1.0 deg R
  double getToeAngle() const override { return 0.0; }

  double getSpindleMass() const override { return kSpindleMass; }
  double getUCAMass() const override { return kUCAMass; }
  double getLCAMass() const override { return kLCAMass; }
  double getUprightMass() const override { return kUprightMass; }

  double getSpindleRadius() const override { return 0.06; }
  double getSpindleWidth() const override { return 0.03; }
  double getUCARadius() const override { return 0.012; }
  double getLCARadius() const override { return 0.014; }
  double getUprightRadius() const override { return 0.02; }

  const ChVector3d& getSpindleInertia() const override { return spindle_inertia_; }
  const ChVector3d& getUCAInertiaMoments() const override { return uca_inertia_; }
  const ChVector3d& getUCAInertiaProducts() const override { return zero_vec_; }
  const ChVector3d& getLCAInertiaMoments() const override { return lca_inertia_; }
  const ChVector3d& getLCAInertiaProducts() const override { return zero_vec_; }
  const ChVector3d& getUprightInertiaMoments() const override { return upright_inertia_; }
  const ChVector3d& getUprightInertiaProducts() const override { return zero_vec_; }

  double getAxleInertia() const override { return is_front_ ? 0.06 : 0.10; }

  double getSpringRestLength() const override { return spring_rest_len_; }
  std::shared_ptr<ChLinkTSDA::ForceFunctor> getSpringForceFunctor() const override {
    return spring_cb_;
  }
  std::shared_ptr<ChLinkTSDA::ForceFunctor> getShockForceFunctor() const override {
    return shock_cb_;
  }

 private:
  VehicleParams p_;
  bool is_front_;
  double spring_rest_len_{0.35};
  std::shared_ptr<ChLinkTSDA::ForceFunctor> spring_cb_;
  std::shared_ptr<ChLinkTSDA::ForceFunctor> shock_cb_;

  ChVector3d spindle_inertia_{0.002, 0.004, 0.002};
  ChVector3d uca_inertia_{0.004, 0.001, 0.005};
  ChVector3d lca_inertia_{0.007, 0.002, 0.009};
  ChVector3d upright_inertia_{0.005, 0.006, 0.002};
  ChVector3d zero_vec_{0.0, 0.0, 0.0};
};

// -----------------------------------------------------------------------------
// Formula Student torsion-bar Anti-Roll Bar (front & rear).
// -----------------------------------------------------------------------------
class FsAntirollBar final : public ChAntirollBarRSD {
 public:
  FsAntirollBar(const std::string& name, double half_track, double stiffness_nm_rad)
      : ChAntirollBarRSD(name),
        arm_len_(std::max(0.24, std::min(0.42, half_track * 0.58))),
        stiffness_(stiffness_nm_rad) {}

 protected:
  double getArmMass() const override { return 0.35; }
  ChVector3d getArmInertia() override { return ChVector3d(0.005, 0.002, 0.005); }
  double getArmLength() const override { return arm_len_; }
  double getArmWidth() const override { return 0.14; }
  double getDroplinkHeight() const override { return -0.075; }
  double getArmRadius() const override { return 0.009; }
  double getSpringCoefficient() const override { return stiffness_; }
  double getDampingCoefficient() const override { return 8.0; }

 private:
  double arm_len_;
  double stiffness_;
};

// -----------------------------------------------------------------------------
// Formula Student Rack-and-Pinion steering (calibrated to VehicleParams::max_steering_angle_rad).
// -----------------------------------------------------------------------------
class FsRackPinion final : public ChRackPinion {
 public:
  FsRackPinion(const std::string& name, double max_steer_rad)
      : ChRackPinion(name),
        max_rack_displ_(kSteerArmLen * std::sin(clamp(max_steer_rad, 0.10, 0.65))) {}

  double GetSteeringLinkMass() const override { return 1.0; }
  ChVector3d GetSteeringLinkInertia() const override { return ChVector3d(0.02, 0.001, 0.02); }
  double GetSteeringLinkCOM() const override { return 0.0; }
  double GetSteeringLinkRadius() const override { return 0.015; }
  double GetSteeringLinkLength() const override { return 0.44; }
  double GetPinionRadius() const override { return kPinionRadius; }
  double GetMaxAngle() const override { return max_rack_displ_ / kPinionRadius; }

 private:
  double max_rack_displ_;
};

// -----------------------------------------------------------------------------
// Formula Student 10" wheel hub + rim.
// -----------------------------------------------------------------------------
class FsWheel final : public ChWheel {
 public:
  FsWheel(const std::string& name, double radius_m)
      : ChWheel(name), radius_(radius_m), inertia_(0.045, 0.085, 0.045) {}

  double GetWheelMass() const override { return kWheelMass; }
  const ChVector3d& GetWheelInertia() const override { return inertia_; }
  double GetRadius() const override { return radius_; }
  double GetWidth() const override { return 0.19; }

 private:
  double radius_;
  ChVector3d inertia_;
};

// -----------------------------------------------------------------------------
// Formula Student simple hydraulic brake (front/rear bias split).
// -----------------------------------------------------------------------------
class FsBrake final : public ChBrakeSimple {
 public:
  FsBrake(const std::string& name, double max_torque_nm)
      : ChBrakeSimple(name), max_torque_(max_torque_nm) {}

  double GetMaxBrakingTorque() override { return max_torque_; }

 private:
  double max_torque_;
};

// -----------------------------------------------------------------------------
// Formula Student RWD driveline with Torsen limited-slip differential.
// -----------------------------------------------------------------------------
class FsDrivelineRwdLsd final : public ChSimpleDriveline {
 public:
  explicit FsDrivelineRwdLsd(const std::string& name) : ChSimpleDriveline(name) {}

 protected:
  double GetFrontTorqueFraction() const override { return 0.0; }
  double GetFrontDifferentialMaxBias() const override { return 1.0; }
  double GetRearDifferentialMaxBias() const override { return 2.5; }
};

// -----------------------------------------------------------------------------
// Formula Student single-speed electric powertrain (instant torque from 0 RPM).
// -----------------------------------------------------------------------------
class FsElectricEngine final : public ChEngineSimpleMap {
 public:
  FsElectricEngine(const std::string& name, const VehicleParams& p)
      : ChEngineSimpleMap(name),
        max_motor_torque_(std::max(50.0, p.max_drive_torque_nm) / kGearRatio),
        max_motor_speed_((std::max(10.0, p.max_speed_m_s) / std::max(0.05, p.wheel_radius_m)) *
                         kGearRatio) {}

  double GetMaxEngineSpeed() override { return max_motor_speed_ * 1.15; }

  void SetEngineTorqueMaps(ChFunctionInterp& map0, ChFunctionInterp& mapF) override {
    map0.AddPoint(-100.0, 0.0);
    map0.AddPoint(0.0, 0.0);
    map0.AddPoint(max_motor_speed_ * 1.2, 0.0);

    mapF.AddPoint(-100.0, max_motor_torque_);
    mapF.AddPoint(0.0, max_motor_torque_);
    mapF.AddPoint(max_motor_speed_ * 0.92, max_motor_torque_);
    mapF.AddPoint(max_motor_speed_ * 1.05, max_motor_torque_ * 0.15);
    mapF.AddPoint(max_motor_speed_ * 1.20, 0.0);
  }

 private:
  double max_motor_torque_;
  double max_motor_speed_;
};

class FsSingleSpeedTransmission final : public ChAutomaticTransmissionSimpleMap {
 public:
  explicit FsSingleSpeedTransmission(const std::string& name)
      : ChAutomaticTransmissionSimpleMap(name) {}

  void SetGearRatios(std::vector<double>& fwd, double& rev) override {
    rev = -1.0 / kGearRatio;
    fwd.push_back(1.0 / kGearRatio);
  }

  void SetShiftPoints(std::vector<std::pair<double, double>>& /*shift_bands*/) override {}
};

// -----------------------------------------------------------------------------
// Formula Student 16x7.5-10 slick tire using Chrono::Vehicle TMeasy
// (combined slip, vertical load sensitivity, pneumatic trail, dynamic relaxation).
// -----------------------------------------------------------------------------
class FsTMeasyTire final : public ChTMeasyTire {
 public:
  FsTMeasyTire(const std::string& name, const VehicleParams& p)
      : ChTMeasyTire(name), p_(p), inertia_(0.055, 0.115, 0.055) {}

  double GetTireMass() const override { return kTireMass; }
  ChVector3d GetTireInertia() const override { return inertia_; }

  void SetTMeasyParams() override {
    const double pn = std::max(250.0, 0.25 * p_.mass_kg * kGravity);
    const double cz = 110000.0;  // FS slick vertical stiffness [N/m]
    const double dz = 2.0 * 0.08 * std::sqrt(cz * kTireMass);

    SetVerticalStiffness(cz);
    SetRollingResistanceCoefficient(clamp(p_.rolling_resistance, 0.005, 0.05));

    m_unloaded_radius = p_.wheel_radius_m;
    m_rim_radius = std::min(p_.wheel_radius_m * 0.65, 0.127);  // 10" rim
    m_width = 0.19;

    // Road friction mu_road handles wet scaling <= kRefDryMu; extra dry grip > kRefDryMu is baked here.
    const double base_mu = std::max(kRefDryMu, p_.pacejka_d);

    m_par.pn = pn;
    m_par.pn_max = 4.5 * pn;
    m_par.mu_0 = 1.0;
    m_par.dz = dz;

    // Longitudinal slick curve (with ~10% load sensitivity at 2*pn)
    m_par.dfx0_pn = 20.0 * base_mu * pn;
    m_par.dfx0_p2n = 17.5 * base_mu * (2.0 * pn);
    m_par.fxm_pn = 1.00 * base_mu * pn;
    m_par.fxm_p2n = 0.90 * base_mu * (2.0 * pn);
    m_par.fxs_pn = 0.84 * base_mu * pn;
    m_par.fxs_p2n = 0.76 * base_mu * (2.0 * pn);
    m_par.sxm_pn = 0.11;
    m_par.sxm_p2n = 0.13;
    m_par.sxs_pn = 0.65;
    m_par.sxs_p2n = 0.65;

    // Lateral slick curve (sharp FS cornering stiffness + load sensitivity)
    const double lat_stiff = std::max(8.0, p_.pacejka_b * p_.pacejka_c);
    m_par.dfy0_pn = lat_stiff * base_mu * pn;
    m_par.dfy0_p2n = 0.88 * lat_stiff * base_mu * (2.0 * pn);
    m_par.fym_pn = 1.00 * base_mu * pn;
    m_par.fym_p2n = 0.90 * base_mu * (2.0 * pn);
    m_par.fys_pn = 0.85 * base_mu * pn;
    m_par.fys_p2n = 0.77 * base_mu * (2.0 * pn);
    m_par.sym_pn = 0.16;
    m_par.sym_p2n = 0.18;
    m_par.sys_pn = 0.65;
    m_par.sys_p2n = 0.65;

    // Pneumatic trail (self-aligning torque)
    m_par.nL0_pn = 0.16;
    m_par.sq0_pn = 0.28;
    m_par.sqe_pn = 0.65;
    m_par.nL0_p2n = 0.18;
    m_par.sq0_p2n = 0.30;
    m_par.sqe_p2n = 0.65;
  }

 private:
  VehicleParams p_;
  ChVector3d inertia_;
};

// -----------------------------------------------------------------------------
// Complete Formula Student ChWheeledVehicle assembly.
// -----------------------------------------------------------------------------
class FsChronoVehicle final : public ChWheeledVehicle {
 public:
  explicit FsChronoVehicle(const VehicleParams& p)
      : ChWheeledVehicle("FsChronoVehicle", ChContactMethod::NSC), p_(p) {
    // Tight iterative solver for deterministic, stiff double-wishbone kinematics.
    m_system->SetGravitationalAcceleration(ChVector3d(0.0, 0.0, -kGravity));
    m_system->SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    m_system->GetSolver()->AsIterative()->SetMaxIterations(120);

    m_chassis = chrono_types::make_shared<FsChassis>(p_);

    m_axles.resize(2);
    m_axles[0] = chrono_types::make_shared<ChAxle>();
    m_axles[1] = chrono_types::make_shared<ChAxle>();

    m_axles[0]->m_suspension =
        chrono_types::make_shared<FsDoubleWishbone>("FrontSusp", p_, true, 28000.0, 1200.0);
    m_axles[1]->m_suspension =
        chrono_types::make_shared<FsDoubleWishbone>("RearSusp", p_, false, 30000.0, 1300.0);

    const double half_tw = 0.5 * p_.track_width_m;
    m_axles[0]->m_antirollbar = chrono_types::make_shared<FsAntirollBar>("FrontARB", half_tw, 160.0);
    m_axles[1]->m_antirollbar = chrono_types::make_shared<FsAntirollBar>("RearARB", half_tw, 110.0);

    m_axles[0]->m_wheels.resize(2);
    m_axles[0]->m_wheels[0] = chrono_types::make_shared<FsWheel>("Wheel_FL", p_.wheel_radius_m);
    m_axles[0]->m_wheels[1] = chrono_types::make_shared<FsWheel>("Wheel_FR", p_.wheel_radius_m);
    m_axles[1]->m_wheels.resize(2);
    m_axles[1]->m_wheels[0] = chrono_types::make_shared<FsWheel>("Wheel_RL", p_.wheel_radius_m);
    m_axles[1]->m_wheels[1] = chrono_types::make_shared<FsWheel>("Wheel_RR", p_.wheel_radius_m);

    // 70/30 front/rear hydraulic brake torque split (prevents rear-first lockup under weight transfer).
    const double total_brake_torque = p_.mass_kg * p_.max_decel_m_s2 * p_.wheel_radius_m * 1.15;
    const double front_brake_t = 0.5 * 0.70 * total_brake_torque;
    const double rear_brake_t = 0.5 * 0.30 * total_brake_torque;
    m_axles[0]->m_brake_left = chrono_types::make_shared<FsBrake>("Brake_FL", front_brake_t);
    m_axles[0]->m_brake_right = chrono_types::make_shared<FsBrake>("Brake_FR", front_brake_t);
    m_axles[1]->m_brake_left = chrono_types::make_shared<FsBrake>("Brake_RL", rear_brake_t);
    m_axles[1]->m_brake_right = chrono_types::make_shared<FsBrake>("Brake_RR", rear_brake_t);

    m_steerings.resize(1);
    m_steerings[0] = chrono_types::make_shared<FsRackPinion>("Steering", p_.max_steering_angle_rad);

    m_driveline = chrono_types::make_shared<FsDrivelineRwdLsd>("Driveline");
  }

  unsigned int GetNumberAxles() const override { return 2; }
  double GetWheelbase() const override { return p_.wheelbase_m; }
  double GetMinTurningRadius() const override {
    return p_.wheelbase_m / std::max(0.1, std::tan(p_.max_steering_angle_rad));
  }

  void Initialize(const ChCoordsys<>& chassisPos, double chassisFwdVel = 0.0) override {
    m_chassis->Initialize(m_system, chassisPos, chassisFwdVel, WheeledCollisionFamily::CHASSIS);

    // Steering rack aligned with front suspension TIEROD_C hardpoints.
    m_steerings[0]->Initialize(m_chassis, ChVector3d(p_.wheelbase_m - 0.12, 0.0, -0.02), QUNIT);

    // Front axle at +wheelbase_m, Rear axle at 0.0 (rear-axle base_link origin).
    m_axles[0]->Initialize(m_chassis, nullptr, m_steerings[0], ChVector3d(p_.wheelbase_m, 0.0, 0.0),
                           ChVector3d(p_.wheelbase_m - 0.14, 0.0, -0.02), 0.0, 0.0, 0.0);
    m_axles[1]->Initialize(m_chassis, nullptr, nullptr, ChVector3d(0.0, 0.0, 0.0),
                           ChVector3d(-0.14, 0.0, -0.02), 0.0, 0.0, 0.0);

    std::vector<int> driven_axles = {0, 1};
    m_driveline->Initialize(m_chassis, m_axles, driven_axles);

    ChWheeledVehicle::Initialize(chassisPos, chassisFwdVel);

    // Attach aerodynamic drag + downforce load.
    m_chassis->AddExternalForceTorque(chrono_types::make_shared<FsAeroForce>(p_));

    // Attach single-speed electric powertrain.
    auto engine = chrono_types::make_shared<FsElectricEngine>("Engine", p_);
    auto transmission = chrono_types::make_shared<FsSingleSpeedTransmission>("Transmission");
    auto powertrain = chrono_types::make_shared<ChPowertrainAssembly>(engine, transmission);
    InitializePowertrain(powertrain);

    // Attach TMeasy tires to all four wheels.
    for (int axle = 0; axle < 2; ++axle) {
      for (int side = 0; side < 2; ++side) {
        const std::string tname =
            (axle == 0 ? "Tire_F" : "Tire_R") + std::string(side == 0 ? "L" : "R");
        auto tire = chrono_types::make_shared<FsTMeasyTire>(tname, p_);
        InitializeTire(tire, m_axles[axle]->m_wheels[side], VisualizationType::NONE,
                       ChTire::CollisionType::SINGLE_POINT);
      }
    }
  }

 private:
  VehicleParams p_;
};

}  // namespace

// -----------------------------------------------------------------------------
// IVehicleModel adapter wrapping Project Chrono (Chrono::Vehicle).
// -----------------------------------------------------------------------------
class ChronoVehicleModel final : public IVehicleModel {
 public:
  explicit ChronoVehicleModel(const VehicleParams& params) : p_(params) { reset(Pose6Dof{}); }

  void reset(const Pose6Dof& initial_pose) override {
    const float road_mu = static_cast<float>(clamp(p_.pacejka_d / kRefDryMu, 0.15, 1.0));
    terrain_ = std::make_unique<FlatTerrain>(0.0, road_mu);
    vehicle_ = std::make_unique<FsChronoVehicle>(p_);

    // Static tire deflection under quarter-car weight (~4.7 mm).
    const double static_tire_defl = (0.25 * p_.mass_kg * kGravity) / 110000.0;
    const double init_z = initial_pose.z + p_.wheel_radius_m - static_tire_defl;

    const ChQuaternion<> init_rot =
        QuatFromAngleZ(initial_pose.yaw) * QuatFromAngleY(initial_pose.pitch) *
        QuatFromAngleX(initial_pose.roll);
    vehicle_->Initialize(ChCoordsys<>(ChVector3d(initial_pose.x, initial_pose.y, init_z), init_rot),
                         0.0);
    vehicle_->SetChassisVisualizationType(VisualizationType::NONE);
    vehicle_->SetSuspensionVisualizationType(VisualizationType::NONE);
    vehicle_->SetSteeringVisualizationType(VisualizationType::NONE);
    vehicle_->SetWheelVisualizationType(VisualizationType::NONE);
    vehicle_->SetTireVisualizationType(VisualizationType::NONE);
    vehicle_->SetWheelCollide(false);

    // Calibrate equilibrium ride height reference so pose.z == initial_pose.z at rest.
    z_ref_offset_ = init_z - initial_pose.z;

    sim_time_ = 0.0;
    current_steer_ = 0.0;
    state_ = VehicleDynamicsState{};
    state_.pose = initial_pose;
  }

  VehicleDynamicsState step(const ControlCommand& cmd, double dt) override {
    // 1. Steering actuator PT1 lag + rate limit (matches VehicleParams contract).
    const double target_steer =
        clamp(cmd.steering_angle, -p_.max_steering_angle_rad, p_.max_steering_angle_rad);
    const double max_dsteer = p_.max_steering_rate_rad_s * dt;
    const double tau_steer = 0.03;
    const double pt1_step = clamp(dt / tau_steer, 0.0, 1.0) * (target_steer - current_steer_);
    current_steer_ += clamp(pt1_step, -max_dsteer, max_dsteer);
    current_steer_ =
        clamp(current_steer_, -p_.max_steering_angle_rad, p_.max_steering_angle_rad);

    const double sin_max = std::max(1e-3, std::sin(p_.max_steering_angle_rad));
    const double norm_steer = clamp(std::sin(current_steer_) / sin_max, -1.0, 1.0);

    // 2. Longitudinal control -> throttle / brake mapping.
    const double max_drive_t = std::max(50.0, p_.max_drive_torque_nm);
    const double max_brake_f = p_.mass_kg * p_.max_decel_m_s2 * 1.15;
    double throttle = 0.0;
    double braking = 0.0;

    if (cmd.longitudinal_mode == LongitudinalMode::Acceleration) {
      const double a_cmd = clamp(cmd.acceleration, -p_.max_decel_m_s2, p_.max_accel_m_s2);
      const double vx = std::max(0.0, state_.vx);
      const double aero_drag = 0.5 * p_.air_density * p_.drag_coeff_area * vx * vx;
      const double downforce = 0.5 * p_.air_density * p_.downforce_coeff_area * vx * vx;
      const double roll_res = p_.rolling_resistance * (p_.mass_kg * kGravity + downforce);
      const double fx_des = p_.mass_kg * a_cmd + aero_drag + roll_res;

      if (a_cmd >= 0.0 && fx_des > 0.0) {
        throttle = clamp((fx_des * p_.wheel_radius_m) / max_drive_t, 0.0, 1.0);
        braking = 0.0;
      } else {
        const double brake_f = std::max(0.0, -p_.mass_kg * a_cmd - aero_drag - roll_res);
        throttle = 0.0;
        braking = clamp(brake_f / std::max(1.0, max_brake_f), 0.0, 1.0);
        // Hold brakes firmly when stopping at very low speed.
        if (a_cmd < -0.05 && state_.vx < 0.25) {
          braking = std::max(braking, 0.6);
        }
      }
    } else {
      const double drive_t = clamp(cmd.drive_torque, -max_drive_t, max_drive_t);
      braking = clamp(cmd.brake, 0.0, 1.0);
      if (drive_t >= 0.0) {
        throttle = clamp(drive_t / max_drive_t, 0.0, 1.0);
      } else {
        throttle = 0.0;
        const double regen_brake = (-drive_t / p_.wheel_radius_m) / std::max(1.0, max_brake_f);
        braking = clamp(braking + regen_brake, 0.0, 1.0);
      }
    }

    // Speed limiter, RWD traction control, and ABS wheel-lockup guard.
    if (state_.vx >= p_.max_speed_m_s) {
      throttle = 0.0;
    }
    const double inv_r = 1.0 / std::max(0.05, p_.wheel_radius_m);
    const double w_free = std::max(0.0, state_.vx) * inv_r;
    const double mu_ratio = clamp(p_.pacejka_d / kRefDryMu, 0.35, 1.0);
    if (throttle > 0.0) {
      const double w_rear_max = std::max(state_.wheels.rl_rad_s, state_.wheels.rr_rad_s);
      const double w_cap = std::max(w_free * (1.0 + 0.16 * mu_ratio), w_free + 3.5 * mu_ratio);
      const double w_soft = std::max(w_free * (1.0 + 0.08 * mu_ratio), w_free + 1.8 * mu_ratio);
      if (w_rear_max >= w_cap) {
        throttle = 0.0;
      } else if (w_rear_max > w_soft && w_cap > w_soft) {
        throttle *= clamp((w_cap - w_rear_max) / (w_cap - w_soft), 0.0, 1.0);
      }
    }
    if (braking > 0.0 && state_.vx > 1.5) {
      const double w_min = std::min(
          std::min(state_.wheels.fl_rad_s, state_.wheels.fr_rad_s),
          std::min(state_.wheels.rl_rad_s, state_.wheels.rr_rad_s));
      const double w_abs_hard = w_free * (1.0 - 0.18 * mu_ratio);
      const double w_abs_soft = w_free * (1.0 - 0.09 * mu_ratio);
      if (w_min <= w_abs_hard) {
        braking = 0.0;
      } else if (w_min < w_abs_soft && w_abs_soft > w_abs_hard) {
        braking *= clamp((w_min - w_abs_hard) / (w_abs_soft - w_abs_hard), 0.0, 1.0);
      }
    }

    // 3. Synchronize & advance Chrono multi-body system (substep if caller passes dt > 2 ms).
    DriverInputs inputs{};
    inputs.m_steering = norm_steer;
    inputs.m_throttle = throttle;
    inputs.m_braking = braking;
    inputs.m_clutch = 0.0;

    const double max_substep = 0.001;
    const int n_sub = std::max(1, static_cast<int>(std::ceil(dt / max_substep - 1e-9)));
    const double h = dt / static_cast<double>(n_sub);
    for (int i = 0; i < n_sub; ++i) {
      vehicle_->Synchronize(sim_time_, inputs, *terrain_);
      vehicle_->Advance(h);
      sim_time_ += h;
    }

    // 4. Read canonical FSDW state (rear-axle pose + CoG body-frame kinematics + 4 wheels).
    const auto chassis = vehicle_->GetChassis();
    const ChVector3d pos_rear = vehicle_->GetPos();
    const ChQuaternion<> rot = vehicle_->GetRot();

    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    quat_to_rpy(rot, roll, pitch, yaw);

    const ChVector3d cog_loc(p_.lr_m, 0.0, p_.cog_height_m - p_.wheel_radius_m);
    const ChVector3d v_cog_abs = chassis->GetPointVelocity(cog_loc);
    const ChVector3d v_cog_loc =
        chassis->GetBody()->GetFrameRefToAbs().TransformDirectionParentToLocal(v_cog_abs);
    const ChVector3d a_cog_loc = chassis->GetPointAcceleration(cog_loc);
    const ChVector3d w_loc = chassis->GetBody()->GetFrameRefToAbs().GetAngVelLocal();

    state_.time = sim_time_;
    state_.pose.x = pos_rear.x();
    state_.pose.y = pos_rear.y();
    state_.pose.z = pos_rear.z() - z_ref_offset_;
    state_.pose.roll = roll;
    state_.pose.pitch = pitch;
    state_.pose.yaw = wrap_angle(yaw);

    state_.vx = v_cog_loc.x();
    state_.vy = v_cog_loc.y();
    state_.roll_rate = w_loc.x();
    state_.pitch_rate = w_loc.y();
    state_.yaw_rate = w_loc.z();

    state_.ax = a_cog_loc.x();
    state_.ay = a_cog_loc.y();
    state_.az = a_cog_loc.z();

    // ChDoubleWishbone mounts m_axle along (0, -1, 0), so forward wheel rolling has negative axle speed.
    state_.wheels.fl_rad_s = -vehicle_->GetSpindleOmega(0, LEFT);
    state_.wheels.fr_rad_s = -vehicle_->GetSpindleOmega(0, RIGHT);
    state_.wheels.rl_rad_s = -vehicle_->GetSpindleOmega(1, LEFT);
    state_.wheels.rr_rad_s = -vehicle_->GetSpindleOmega(1, RIGHT);
    state_.wheels.steering_angle =
        0.5 * (vehicle_->GetSteeringAngle(0, LEFT) + vehicle_->GetSteeringAngle(0, RIGHT));
    state_.wheels.motor_torque = throttle * max_drive_t;

    return state_;
  }

  const VehicleDynamicsState& state() const override { return state_; }
  std::string backend_name() const override { return "chrono-vehicle"; }

 private:
  VehicleParams p_;
  std::unique_ptr<FlatTerrain> terrain_;
  std::unique_ptr<FsChronoVehicle> vehicle_;
  VehicleDynamicsState state_{};
  double sim_time_{0.0};
  double current_steer_{0.0};
  double z_ref_offset_{0.203};
};

std::unique_ptr<IVehicleModel> create_chrono_vehicle_model(const VehicleParams& params) {
  return std::make_unique<ChronoVehicleModel>(params);
}

}  // namespace fsdw
