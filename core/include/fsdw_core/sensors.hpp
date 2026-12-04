#pragma once

#include "fsdw_core/types.hpp"

#include <random>
#include <vector>

namespace fsdw {

struct SensorNoiseConfig {
  // IMU Allan-variance style parameters
  double gyro_arw{0.0002};
  double gyro_bias_rw{0.00001};
  double accel_vrw{0.002};
  double accel_bias_rw{0.0001};

  // GNSS
  Vec3 gnss_lever_arm{0.2, 0.0, 1.0};
  double gnss_pos_std_m{0.02};
  double gnss_vel_std_m_s{0.03};
  double gnss_heading_std_rad{0.005};

  // Mock perception
  double mock_max_range_m{25.0};
  double mock_fov_rad{2.2};  // +/- 63 deg
  double mock_pos_noise_base_m{0.04};
  double mock_pos_noise_per_m{0.01};
  double mock_miss_prob_per_m{0.004};
  double mock_color_error_prob{0.02};
};

class SensorSuite {
 public:
  SensorSuite(const SensorNoiseConfig& cfg, uint64_t seed);

  void reset(uint64_t seed);
  void update_substep(const VehicleDynamicsState& gt, double dt);

  ImuMeasurement sample_imu(const VehicleDynamicsState& gt);
  GnssMeasurement sample_gnss(const VehicleDynamicsState& gt);
  std::vector<DetectedCone> sample_mock_cones(
      const VehicleDynamicsState& gt,
      const std::vector<Cone>& world_cones);

 private:
  SensorNoiseConfig cfg_;
  std::mt19937_64 rng_;
  std::normal_distribution<double> normal_{0.0, 1.0};
  std::uniform_real_distribution<double> uniform_{0.0, 1.0};

  Vec3 gyro_bias_{};
  Vec3 accel_bias_{};
};

}  // namespace fsdw
