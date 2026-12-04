#include "fsdw_core/sensors.hpp"

#include <cmath>

namespace fsdw {

namespace {
constexpr double kGravity = 9.80665;
}

SensorSuite::SensorSuite(const SensorNoiseConfig& cfg, uint64_t seed)
    : cfg_(cfg), rng_(seed) {}

void SensorSuite::reset(uint64_t seed) {
  rng_.seed(seed);
  gyro_bias_ = Vec3{};
  accel_bias_ = Vec3{};
}

void SensorSuite::update_substep(const VehicleDynamicsState& /*gt*/, double dt) {
  const double sqrt_dt = std::sqrt(dt);
  gyro_bias_.x += cfg_.gyro_bias_rw * sqrt_dt * normal_(rng_);
  gyro_bias_.y += cfg_.gyro_bias_rw * sqrt_dt * normal_(rng_);
  gyro_bias_.z += cfg_.gyro_bias_rw * sqrt_dt * normal_(rng_);

  accel_bias_.x += cfg_.accel_bias_rw * sqrt_dt * normal_(rng_);
  accel_bias_.y += cfg_.accel_bias_rw * sqrt_dt * normal_(rng_);
  accel_bias_.z += cfg_.accel_bias_rw * sqrt_dt * normal_(rng_);
}

ImuMeasurement SensorSuite::sample_imu(const VehicleDynamicsState& gt) {
  ImuMeasurement m{};
  m.time = gt.time;
  // Specific force in body frame (includes gravity projection onto tilted body)
  const double gx = -kGravity * std::sin(gt.pose.pitch);
  const double gy = kGravity * std::sin(gt.pose.roll) * std::cos(gt.pose.pitch);
  const double gz = kGravity * std::cos(gt.pose.roll) * std::cos(gt.pose.pitch);

  m.linear_acceleration.x = gt.ax + gx + accel_bias_.x + cfg_.accel_vrw * normal_(rng_);
  m.linear_acceleration.y = gt.ay + gy + accel_bias_.y + cfg_.accel_vrw * normal_(rng_);
  m.linear_acceleration.z = gt.az + gz + accel_bias_.z + cfg_.accel_vrw * normal_(rng_);

  m.angular_velocity.x = gt.roll_rate + gyro_bias_.x + cfg_.gyro_arw * normal_(rng_);
  m.angular_velocity.y = gt.pitch_rate + gyro_bias_.y + cfg_.gyro_arw * normal_(rng_);
  m.angular_velocity.z = gt.yaw_rate + gyro_bias_.z + cfg_.gyro_arw * normal_(rng_);
  return m;
}

GnssMeasurement SensorSuite::sample_gnss(const VehicleDynamicsState& gt) {
  const double cos_y = std::cos(gt.pose.yaw);
  const double sin_y = std::sin(gt.pose.yaw);

  // Lever arm transformed into map frame
  const double ant_x = gt.pose.x + cfg_.gnss_lever_arm.x * cos_y - cfg_.gnss_lever_arm.y * sin_y;
  const double ant_y = gt.pose.y + cfg_.gnss_lever_arm.x * sin_y + cfg_.gnss_lever_arm.y * cos_y;
  const double ant_z = gt.pose.z + cfg_.gnss_lever_arm.z;

  const double world_vx = gt.vx * cos_y - gt.vy * sin_y;
  const double world_vy = gt.vx * sin_y + gt.vy * cos_y;

  GnssMeasurement g{};
  g.time = gt.time;
  g.x = ant_x + cfg_.gnss_pos_std_m * normal_(rng_);
  g.y = ant_y + cfg_.gnss_pos_std_m * normal_(rng_);
  g.z = ant_z + 1.5 * cfg_.gnss_pos_std_m * normal_(rng_);
  g.vx = world_vx + cfg_.gnss_vel_std_m_s * normal_(rng_);
  g.vy = world_vy + cfg_.gnss_vel_std_m_s * normal_(rng_);
  g.heading = gt.pose.yaw + cfg_.gnss_heading_std_rad * normal_(rng_);
  g.rtk_status = 3;  // RTK_FIXED
  return g;
}

std::vector<DetectedCone> SensorSuite::sample_mock_cones(
    const VehicleDynamicsState& gt,
    const std::vector<Cone>& world_cones) {
  std::vector<DetectedCone> out;
  const double cos_y = std::cos(-gt.pose.yaw);
  const double sin_y = std::sin(-gt.pose.yaw);
  const double half_fov = 0.5 * cfg_.mock_fov_rad;

  for (const auto& c : world_cones) {
    if (c.knocked_over) continue;
    const double dx = c.x - gt.pose.x;
    const double dy = c.y - gt.pose.y;
    const double lx = dx * cos_y - dy * sin_y;
    const double ly = dx * sin_y + dy * cos_y;
    const double range = std::hypot(lx, ly);
    if (lx < 0.3 || range > cfg_.mock_max_range_m) continue;
    const double bearing = std::atan2(ly, lx);
    if (std::abs(bearing) > half_fov) continue;

    // Range-dependent miss probability
    const double miss_p = std::min(0.95, cfg_.mock_miss_prob_per_m * range);
    if (uniform_(rng_) < miss_p) continue;

    const double sigma = cfg_.mock_pos_noise_base_m + cfg_.mock_pos_noise_per_m * range;
    ConeColor detected_color = c.color;
    if (uniform_(rng_) < cfg_.mock_color_error_prob) {
      detected_color = ConeColor::Unknown;
    }

    DetectedCone dc{};
    dc.id = c.id;
    dc.color = detected_color;
    dc.x = lx + sigma * normal_(rng_);
    dc.y = ly + sigma * normal_(rng_);
    dc.z = c.z;
    dc.confidence = std::max(0.1, 1.0 - miss_p);
    out.push_back(dc);
  }
  return out;
}

}  // namespace fsdw
