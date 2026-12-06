#pragma once

#include "fsdw_core/types.hpp"

#include <cstdint>
#include <random>
#include <string>
#include <vector>

namespace fsdw {

// Packed point layout matching ROS 2 PointCloud2 fields (x, y, z, intensity, t, ring).
struct LidarPoint {
  float x{0.0f};
  float y{0.0f};
  float z{0.0f};
  float intensity{0.0f};
  float t{0.0f};           // Per-point time offset from scan start (s) for de-skewing
  uint16_t ring{0};
  int32_t cone_id{-1};     // Ground-truth semantic ID (>=0 = cone ID, -1 = ground, -2 = static map obstacle/wall)
};

struct LidarConfig {
  bool enabled{true};
  std::string model{"fsdw-32"};
  Pose6Dof extrinsics{1.65, 0.0, 0.35, 0.0, 0.0, 0.0};
  int num_rings{24};
  int azimuth_steps{360};
  double v_fov_min_rad{-0.22};   // -12.6 deg
  double v_fov_max_rad{0.08};    // +4.6 deg
  double h_fov_min_rad{-1.5708}; // -90 deg (front hemisphere for fast FS perception)
  double h_fov_max_rad{1.5708};  // +90 deg
  double min_range_m{0.4};
  double max_range_m{28.0};
  double range_noise_std_m{0.015};
  double dropout_prob{0.0};       // Random beam dropout probability [0, 1] (wet/dark surfaces)
  double rain_clutter_prob{0.0};  // Per-ray near-range rain/fog clutter probability [0, 1]
  double small_cone_radius_m{0.114};
  double small_cone_height_m{0.325};
  double large_cone_radius_m{0.1425};
  double large_cone_height_m{0.505};
};

// Headless 3D ray-caster operating on the canonical track cone list and ground plane.
// Sweeps azimuth slices at 1 kHz using the exact 6-DOF vehicle pose for realistic motion distortion.
class LidarRaycaster {
 public:
  LidarRaycaster(const LidarConfig& cfg, uint64_t seed);

  void reset(uint64_t seed);
  void begin_scan(double scan_start_time);

  // Cast slice [slice_idx / total_slices, (slice_idx + 1) / total_slices) at the given 1 kHz 6-DOF pose.
  void cast_slice(
      const Pose6Dof& vehicle_pose,
      const std::vector<Cone>& world_cones,
      double sim_time,
      int slice_idx,
      int total_slices,
      const std::vector<StaticObstacle>& world_obstacles = {});

  const std::vector<LidarPoint>& points() const { return points_; }
  std::string pack_pointcloud2_bytes() const;

 private:
  LidarConfig cfg_;
  std::mt19937_64 rng_;
  std::normal_distribution<double> normal_{0.0, 1.0};
  double scan_start_time_{0.0};
  std::vector<double> ring_sin_;
  std::vector<double> ring_cos_;
  std::vector<LidarPoint> points_;
};

}  // namespace fsdw
