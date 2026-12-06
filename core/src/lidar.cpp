#include "fsdw_core/lidar.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>

namespace fsdw {

namespace {

struct Mat3 {
  double m[3][3];
  Vec3 mul(const Vec3& v) const {
    return {
        m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
        m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
        m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z,
    };
  }
  Vec3 mul_transpose(const Vec3& v) const {
    return {
        m[0][0] * v.x + m[1][0] * v.y + m[2][0] * v.z,
        m[0][1] * v.x + m[1][1] * v.y + m[2][1] * v.z,
        m[0][2] * v.x + m[1][2] * v.y + m[2][2] * v.z,
    };
  }
};

Mat3 euler_to_rot(double roll, double pitch, double yaw) {
  const double cr = std::cos(roll), sr = std::sin(roll);
  const double cp = std::cos(pitch), sp = std::sin(pitch);
  const double cy = std::cos(yaw), sy = std::sin(yaw);
  Mat3 r{};
  r.m[0][0] = cy * cp;
  r.m[0][1] = cy * sp * sr - sy * cr;
  r.m[0][2] = cy * sp * cr + sy * sr;
  r.m[1][0] = sy * cp;
  r.m[1][1] = sy * sp * sr + cy * cr;
  r.m[1][2] = sy * sp * cr - cy * sr;
  r.m[2][0] = -sp;
  r.m[2][1] = cp * sr;
  r.m[2][2] = cp * cr;
  return r;
}

// Analytical ray intersection against a vertical truncated cone (frustum) centered at (cx, cy, z0..z0+h).
// Returns true and sets t_hit, hit_z_rel in [0, h] on closest valid intersection.
bool intersect_frustum(
    const Vec3& orig,
    const Vec3& dir,
    double cx,
    double cy,
    double z0,
    double r_base,
    double r_top,
    double h,
    double t_min,
    double t_max,
    double& t_hit,
    double& hit_z_rel) {
  // Quick bounding cylinder reject in XY
  const double ox = orig.x - cx;
  const double oy = orig.y - cy;
  const double a_cyl = dir.x * dir.x + dir.y * dir.y;
  if (a_cyl > 1e-12) {
    const double t_closest = -(ox * dir.x + oy * dir.y) / a_cyl;
    if (t_closest < t_min - r_base || t_closest > t_max + r_base) return false;
    const double px = ox + t_closest * dir.x;
    const double py = oy + t_closest * dir.y;
    if (px * px + py * py > r_base * r_base * 1.05) return false;
  }

  // Exact tapered cone equation: (ox + t*dx)^2 + (oy + t*dy)^2 = (r_base + k*(oz + t*dz))^2
  const double oz = orig.z - z0;
  const double k = (r_top - r_base) / h;  // negative slope
  const double r0 = r_base + k * oz;
  const double dr = k * dir.z;

  const double A = dir.x * dir.x + dir.y * dir.y - dr * dr;
  const double B = 2.0 * (ox * dir.x + oy * dir.y - r0 * dr);
  const double C = ox * ox + oy * oy - r0 * r0;

  double best_t = t_max;
  bool hit = false;
  double best_z = 0.0;

  if (std::abs(A) > 1e-12) {
    const double disc = B * B - 4.0 * A * C;
    if (disc >= 0.0) {
      const double sdisc = std::sqrt(disc);
      const double roots[2] = {(-B - sdisc) / (2.0 * A), (-B + sdisc) / (2.0 * A)};
      for (double t : roots) {
        if (t >= t_min && t < best_t) {
          const double zr = oz + t * dir.z;
          if (zr >= 0.0 && zr <= h) {
            best_t = t;
            best_z = zr;
            hit = true;
          }
        }
      }
    }
  }
  if (hit) {
    t_hit = best_t;
    hit_z_rel = best_z;
  }
  return hit;
}

// Exact analytical ray intersection against a yaw-oriented 3D bounding box (OBB)
// with bottom-center (cx, cy, z0), full extents (length_x, width_y, height_z), and CCW yaw.
bool intersect_obb(
    const Vec3& orig,
    const Vec3& dir,
    double cx,
    double cy,
    double z0,
    double cos_yaw,
    double sin_yaw,
    double hx,
    double hy,
    double hz,
    double t_min,
    double t_max,
    double& t_hit) {
  const double dx = orig.x - cx;
  const double dy = orig.y - cy;
  const double dz = orig.z - (z0 + hz);

  // Transform ray into obstacle local frame (rotate by -yaw around +Z)
  const double ox = dx * cos_yaw + dy * sin_yaw;
  const double oy = -dx * sin_yaw + dy * cos_yaw;
  const double oz = dz;

  const double lx = dir.x * cos_yaw + dir.y * sin_yaw;
  const double ly = -dir.x * sin_yaw + dir.y * cos_yaw;
  const double lz = dir.z;

  double tmin = t_min;
  double tmax = t_max;

  auto clip_slab = [&](double o, double d, double h) -> bool {
    if (std::abs(d) < 1e-12) {
      return (o >= -h && o <= h);
    }
    const double inv_d = 1.0 / d;
    double t1 = (-h - o) * inv_d;
    double t2 = (h - o) * inv_d;
    if (t1 > t2) std::swap(t1, t2);
    tmin = std::max(tmin, t1);
    tmax = std::min(tmax, t2);
    return tmin <= tmax;
  };

  if (!clip_slab(ox, lx, hx)) return false;
  if (!clip_slab(oy, ly, hy)) return false;
  if (!clip_slab(oz, lz, hz)) return false;

  if (tmin >= t_min && tmin < t_max) {
    t_hit = tmin;
    return true;
  }
  return false;
}

// Physically motivated cone intensity profile (stripe reflectivity + body color reflectance).
float cone_intensity(ConeColor color, double z_rel, double h) {
  const double frac = z_rel / std::max(1e-3, h);
  if (color == ConeColor::OrangeLarge) {
    // Two white retro-reflective stripes on big orange cones
    if ((frac >= 0.25 && frac <= 0.42) || (frac >= 0.58 && frac <= 0.75)) {
      return 230.0f;
    }
    return 100.0f;
  }
  // Single central retro-reflective stripe on small cones
  if (frac >= 0.36 && frac <= 0.64) {
    return (color == ConeColor::Yellow) ? 185.0f : 220.0f;
  }
  switch (color) {
    case ConeColor::Yellow:
      return 125.0f;  // bright yellow body
    case ConeColor::Blue:
      return 55.0f;   // darker blue body (distinguishable in intensity distribution)
    case ConeColor::OrangeSmall:
      return 95.0f;
    default:
      return 70.0f;
  }
}

}  // namespace

LidarRaycaster::LidarRaycaster(const LidarConfig& cfg, uint64_t seed)
    : cfg_(cfg), rng_(seed) {
  ring_sin_.resize(cfg_.num_rings);
  ring_cos_.resize(cfg_.num_rings);
  for (int r = 0; r < cfg_.num_rings; ++r) {
    const double frac = (cfg_.num_rings > 1)
                            ? static_cast<double>(r) / static_cast<double>(cfg_.num_rings - 1)
                            : 0.5;
    const double elev = cfg_.v_fov_min_rad + frac * (cfg_.v_fov_max_rad - cfg_.v_fov_min_rad);
    ring_sin_[r] = std::sin(elev);
    ring_cos_[r] = std::cos(elev);
  }
  points_.reserve(static_cast<size_t>(cfg_.num_rings * cfg_.azimuth_steps));
}

void LidarRaycaster::reset(uint64_t seed) {
  rng_.seed(seed);
  points_.clear();
  scan_start_time_ = 0.0;
}

void LidarRaycaster::begin_scan(double scan_start_time) {
  scan_start_time_ = scan_start_time;
  points_.clear();
}

void LidarRaycaster::cast_slice(
    const Pose6Dof& vehicle_pose,
    const std::vector<Cone>& world_cones,
    double sim_time,
    int slice_idx,
    int total_slices,
    const std::vector<StaticObstacle>& world_obstacles) {
  if (!cfg_.enabled || total_slices <= 0) return;

  const int az_begin = (slice_idx * cfg_.azimuth_steps) / total_slices;
  const int az_end = ((slice_idx + 1) * cfg_.azimuth_steps) / total_slices;
  if (az_begin >= az_end) return;

  // Sensor world pose = vehicle 6-DOF pose composed with extrinsics
  const Mat3 rot_veh = euler_to_rot(vehicle_pose.roll, vehicle_pose.pitch, vehicle_pose.yaw);
  const Vec3 ext_world = rot_veh.mul({cfg_.extrinsics.x, cfg_.extrinsics.y, cfg_.extrinsics.z});
  const Vec3 sensor_orig{
      vehicle_pose.x + ext_world.x,
      vehicle_pose.y + ext_world.y,
      vehicle_pose.z + ext_world.z};
  // Compose rotation (assuming sensor extrinsics yaw/pitch/roll usually small/zero)
  const Mat3 rot_ext = euler_to_rot(cfg_.extrinsics.roll, cfg_.extrinsics.pitch, cfg_.extrinsics.yaw);
  Mat3 rot_sensor{};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      rot_sensor.m[i][j] =
          rot_veh.m[i][0] * rot_ext.m[0][j] +
          rot_veh.m[i][1] * rot_ext.m[1][j] +
          rot_veh.m[i][2] * rot_ext.m[2][j];
    }
  }

  // Pre-filter cones within max_range + forward hemisphere in sensor frame
  struct ActiveCone {
    const Cone* cone;
    double r_base;
    double r_top;
    double height;
    double z0;
    double az_center;
    double az_half_span;
  };
  std::vector<ActiveCone> active;
  active.reserve(32);

  const double max_r2 = (cfg_.max_range_m + 0.5) * (cfg_.max_range_m + 0.5);
  for (const auto& c : world_cones) {
    const double dx = c.x - sensor_orig.x;
    const double dy = c.y - sensor_orig.y;
    const double d2 = dx * dx + dy * dy;
    const double min_d2 = c.dragged ? 0.005 : 0.04;
    if (d2 > max_r2 || d2 < min_d2) continue;
    const Vec3 local = rot_sensor.mul_transpose({dx, dy, c.z - sensor_orig.z});
    const double az = std::atan2(local.y, local.x);
    const double dist_xy = std::hypot(local.x, local.y);

    const bool is_large = (c.color == ConeColor::OrangeLarge);
    const double r_base = is_large ? cfg_.large_cone_radius_m : cfg_.small_cone_radius_m;
    const double h_upright = is_large ? cfg_.large_cone_height_m : cfg_.small_cone_height_m;
    // Dragged cones wedged on the nose present full upright height right in front of the LiDAR,
    // occluding forward beams; toppled cones on the asphalt lie flat (~0.13 m tall).
    const double h = c.dragged ? h_upright : (c.knocked_over ? 0.13 : h_upright);
    const double r_eff = c.dragged ? (r_base * 1.30) : (c.knocked_over ? (r_base * 1.4) : r_base);
    const double r_top = c.dragged ? (r_eff * 0.65) : (c.knocked_over ? (r_eff * 0.8) : (is_large ? 0.030 : 0.025));
    const double span = std::atan2(r_eff + 0.05, std::max(0.10, dist_xy)) + 0.04;

    if (az + span < cfg_.h_fov_min_rad || az - span > cfg_.h_fov_max_rad) continue;
    active.push_back({&c, r_eff, r_top, h, c.z, az, span});
  }

  // Pre-filter static map obstacles (walls, barriers, tents, buildings) within max_range
  struct ActiveObstacle {
    const StaticObstacle* obs;
    double hx;
    double hy;
    double hz;
    double cos_yaw;
    double sin_yaw;
    double az_center;
    double az_half_span;
    bool all_azimuths;
  };
  std::vector<ActiveObstacle> active_obs;
  active_obs.reserve(world_obstacles.size());
  for (const auto& o : world_obstacles) {
    if (o.length_x <= 0.0 || o.width_y <= 0.0 || o.height_z <= 0.0) continue;
    const double hx = 0.5 * o.length_x;
    const double hy = 0.5 * o.width_y;
    const double hz = 0.5 * o.height_z;
    const double bound_r = std::hypot(hx, hy);
    const double dx = o.x - sensor_orig.x;
    const double dy = o.y - sensor_orig.y;
    const double dist_xy = std::hypot(dx, dy);
    if (dist_xy - bound_r > cfg_.max_range_m + 0.5) continue;

    const Vec3 local = rot_sensor.mul_transpose({dx, dy, (o.z + hz) - sensor_orig.z});
    const double local_xy = std::hypot(local.x, local.y);
    const double az = std::atan2(local.y, local.x);
    const bool all_az = (local_xy <= bound_r + 0.25);
    const double span = all_az ? 3.2 : (std::asin(std::min(1.0, (bound_r + 0.15) / local_xy)) + 0.05);
    active_obs.push_back({&o, hx, hy, hz, std::cos(o.yaw), std::sin(o.yaw), az, span, all_az});
  }

  const float t_offset = static_cast<float>(std::max(0.0, sim_time - scan_start_time_));
  const double az_span = cfg_.h_fov_max_rad - cfg_.h_fov_min_rad;

  for (int ai = az_begin; ai < az_end; ++ai) {
    const double az_frac = (cfg_.azimuth_steps > 1)
                               ? static_cast<double>(ai) / static_cast<double>(cfg_.azimuth_steps - 1)
                               : 0.5;
    const double az = cfg_.h_fov_min_rad + az_frac * az_span;
    const double cos_az = std::cos(az);
    const double sin_az = std::sin(az);

    // Candidate cones whose azimuth interval overlaps this ray column
    std::vector<const ActiveCone*> col_cones;
    for (const auto& ac : active) {
      if (std::abs(az - ac.az_center) <= ac.az_half_span) {
        col_cones.push_back(&ac);
      }
    }

    // Candidate static obstacles whose azimuth interval overlaps this ray column
    std::vector<const ActiveObstacle*> col_obs;
    for (const auto& ao : active_obs) {
      if (ao.all_azimuths) {
        col_obs.push_back(&ao);
      } else {
        const double d_az = std::abs(std::atan2(std::sin(az - ao.az_center), std::cos(az - ao.az_center)));
        if (d_az <= ao.az_half_span) {
          col_obs.push_back(&ao);
        }
      }
    }

    for (int ri = 0; ri < cfg_.num_rings; ++ri) {
      const Vec3 dir_local{ring_cos_[ri] * cos_az, ring_cos_[ri] * sin_az, ring_sin_[ri]};
      const Vec3 dir_world = rot_sensor.mul(dir_local);

      double best_t = cfg_.max_range_m + 1.0;
      float best_intensity = 0.0f;
      int32_t best_cone_id = -1;
      bool occluded_in_blind_zone = false;

      // 1. Ground plane intersection (z = 0.0)
      if (dir_world.z < -1e-5 && sensor_orig.z > 0.0) {
        const double t_g = -sensor_orig.z / dir_world.z;
        if (t_g >= cfg_.min_range_m && t_g <= cfg_.max_range_m) {
          best_t = t_g;
          best_intensity = 16.0f;
          best_cone_id = -1;
        }
      }

      // 2. Static map obstacles (walls, barriers, tents, buildings) — occlude cones & ground behind them
      for (const ActiveObstacle* ao : col_obs) {
        double t_o = 0.0;
        if (intersect_obb(
                sensor_orig, dir_world, ao->obs->x, ao->obs->y, ao->obs->z,
                ao->cos_yaw, ao->sin_yaw, ao->hx, ao->hy, ao->hz,
                0.05, best_t, t_o)) {
          best_t = t_o;
          best_intensity = ao->obs->reflectivity;
          best_cone_id = -2;
          occluded_in_blind_zone = (t_o < cfg_.min_range_m);
        }
      }

      // 3. Cone frustum intersections (dragged nose cones also occlude inside the near blind zone)
      for (const ActiveCone* ac : col_cones) {
        double t_c = 0.0;
        double z_rel = 0.0;
        const double t_min_cone = ac->cone->dragged ? 0.05 : cfg_.min_range_m;
        if (intersect_frustum(
                sensor_orig, dir_world, ac->cone->x, ac->cone->y, ac->z0,
                ac->r_base, ac->r_top, ac->height, t_min_cone, best_t, t_c, z_rel)) {
          best_t = t_c;
          best_intensity = cone_intensity(ac->cone->color, z_rel, ac->height);
          best_cone_id = ac->cone->id;
          occluded_in_blind_zone = (ac->cone->dragged && t_c < cfg_.min_range_m);
        }
      }

      if (best_t <= cfg_.max_range_m && !occluded_in_blind_zone) {
        std::uniform_real_distribution<double> uni(0.0, 1.0);
        if (cfg_.dropout_prob > 0.0 && uni(rng_) < cfg_.dropout_prob) {
          continue;
        }
        const double noisy_t = std::max(cfg_.min_range_m, best_t + cfg_.range_noise_std_m * normal_(rng_));
        LidarPoint pt{};
        pt.x = static_cast<float>(dir_local.x * noisy_t);
        pt.y = static_cast<float>(dir_local.y * noisy_t);
        pt.z = static_cast<float>(dir_local.z * noisy_t);
        pt.intensity = std::max(1.0f, std::min(255.0f, best_intensity + static_cast<float>(3.0 * normal_(rng_))));
        pt.t = t_offset;
        pt.ring = static_cast<uint16_t>(ri);
        pt.cone_id = best_cone_id;
        points_.push_back(pt);
      } else if (cfg_.rain_clutter_prob > 0.0 && !occluded_in_blind_zone) {
        std::uniform_real_distribution<double> uni(0.0, 1.0);
        if (uni(rng_) < cfg_.rain_clutter_prob) {
          const double r_clutter = cfg_.min_range_m + uni(rng_) * std::min(8.0, cfg_.max_range_m - cfg_.min_range_m);
          LidarPoint pt{};
          pt.x = static_cast<float>(dir_local.x * r_clutter);
          pt.y = static_cast<float>(dir_local.y * r_clutter);
          pt.z = static_cast<float>(dir_local.z * r_clutter);
          pt.intensity = static_cast<float>(12.0 + 18.0 * uni(rng_));
          pt.t = t_offset;
          pt.ring = static_cast<uint16_t>(ri);
          pt.cone_id = -1;
          points_.push_back(pt);
        }
      }
    }
  }
}

std::string LidarRaycaster::pack_pointcloud2_bytes() const {
  // 22 bytes per point: float32 x, y, z, intensity, t + uint16 ring (little-endian)
  constexpr size_t kStep = 22;
  std::string buf(points_.size() * kStep, '\0');
  char* dst = buf.data();
  for (const auto& p : points_) {
    std::memcpy(dst + 0, &p.x, 4);
    std::memcpy(dst + 4, &p.y, 4);
    std::memcpy(dst + 8, &p.z, 4);
    std::memcpy(dst + 12, &p.intensity, 4);
    std::memcpy(dst + 16, &p.t, 4);
    std::memcpy(dst + 20, &p.ring, 2);
    dst += kStep;
  }
  return buf;
}

}  // namespace fsdw
