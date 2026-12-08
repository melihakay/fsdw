#undef NDEBUG
#include "fsdw_core/orchestrator.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>

using namespace fsdw;

namespace {

Track make_accel_track() {
  Track t;
  t.name = "test-accel-75m";
  t.discipline = "acceleration";
  t.closed_loop = false;
  t.start_pose = Pose6Dof{-0.3, 0.0, 0.0, 0.0, 0.0, 0.0};
  t.timing_lines = {
      {"start", "start", {0.0, -2.0}, {0.0, 2.0}},
      {"finish", "finish", {75.0, -2.0}, {75.0, 2.0}},
  };
  for (double x = 0.0; x <= 140.0; x += 10.0) {
    t.centerline.push_back({x, 0.0});
  }
  int id = 0;
  for (double x = 5.0; x <= 75.0; x += 5.0) {
    t.cones.push_back({id++, x, 1.5, 0.0, ConeColor::Blue, false});
    t.cones.push_back({id++, x, -1.5, 0.0, ConeColor::Yellow, false});
  }
  return t;
}

void test_as_ready_dwell_rule() {
  Track t = make_accel_track();
  DisciplineRules r;
  r.min_ready_dwell_s = 5.0;
  RaceControl rc(t, r);
  rc.reset(false);
  rc.set_as_ready(1.0);
  // FSG T 14.9: Must reject Go before 5.0 s dwell
  assert(!rc.trigger_go_signal(4.5, true));
  assert(rc.summary().as_state == AsState::Ready);
  // Must accept Go at >= 5.0 s dwell
  assert(rc.trigger_go_signal(6.0, true));
  assert(rc.summary().as_state == AsState::Driving);
  std::cout << "[PASS] FSG T 14.9 5.0 s AS_READY dwell enforced\n";
}

void test_scoring_formulas() {
  // FSG D 9.1.1 quadratic (Skidpad: Pmax=75, Pmin=0.05*75=3.75, Tmax=1.7*Tmin)
  ScoringConfig skid;
  skid.formula = "quadratic";
  skid.max_points = 75.0;
  skid.p_min_ratio = 0.05;
  skid.t_max_factor = 1.70;
  skid.reference_t_min_s = 5.0;
  const double s_best = RaceControl::compute_discipline_score(skid, 5.0, 4, true, true);
  assert(std::abs(s_best - 75.0) < 1e-6);
  const double s_slow = RaceControl::compute_discipline_score(skid, 9.0, 4, true, true);
  assert(std::abs(s_slow - 3.75) < 1e-6);
  const double s_uss = RaceControl::compute_discipline_score(skid, 5.0, 4, false, true);
  assert(std::abs(s_uss - 0.0) < 1e-6);

  // FSG D 9.3.2 linear (Autocross: Pmax=100, Pmin=10, Tmax=1.4*Tmin)
  ScoringConfig auto_x;
  auto_x.formula = "linear";
  auto_x.max_points = 100.0;
  auto_x.p_min_ratio = 0.10;
  auto_x.t_max_factor = 1.40;
  auto_x.reference_t_min_s = 50.0;
  const double s_mid = RaceControl::compute_discipline_score(auto_x, 60.0, 1, true, true);
  // Tmax=70, ratio=(70-60)/(70-50)=0.5 -> 90*0.5 + 10 = 55.0
  assert(std::abs(s_mid - 55.0) < 1e-6);
  std::cout << "[PASS] FSG D 9.1.1 & D 9.3.2 scoring formulas verified\n";
}

void test_determinism_and_auto_follow_accel() {
  Track t = make_accel_track();
  DisciplineRules r;
  r.discipline = "acceleration";
  r.laps = 1;
  r.stop_required = true;
  r.stop_max_distance_m = 100.0;
  r.stop_max_time_s = 15.0;
  r.stop_max_speed_m_s = 0.1;

  VehicleParams vp;
  SensorNoiseConfig sc;
  AutoFollowConfig af;
  af.target_speed_m_s = 22.0;
  af.max_accel_m_s2 = 10.0;
  OrchestratorConfig oc;
  oc.seed = 42;
  oc.drive_mode = DriveMode::AutoFollow;

  Orchestrator o1(t, r, vp, sc, af, oc);
  Orchestrator o2(t, r, vp, sc, af, oc);

  StepOutput s1{}, s2{};
  for (int i = 0; i < 400 && !o1.is_done(); ++i) {
    s1 = o1.step();
    s2 = o2.step();
    assert(s1.ground_truth.pose.x == s2.ground_truth.pose.x);
    assert(s1.ground_truth.pose.y == s2.ground_truth.pose.y);
    assert(s1.imu.linear_acceleration.x == s2.imu.linear_acceleration.x);
    assert(s1.gnss.x == s2.gnss.x);
  }
  assert(o1.is_done());
  assert(s1.race.status == RaceStatus::Finished);
  assert(s1.race.stopped_cleanly);
  assert(s1.race.cones_hit == 0);
  assert(s1.race.elapsed_time > 3.0 && s1.race.elapsed_time < 8.0);
  std::cout << "[PASS] Bit-exact determinism & 75m acceleration completed in "
            << s1.race.elapsed_time << " s (stopped cleanly)\n";
}

#ifdef FSDW_ENABLE_OCD
void test_open_car_dynamics_backend() {
  Track t = make_accel_track();
  DisciplineRules r;
  r.discipline = "acceleration";
  r.laps = 1;
  r.stop_required = true;
  r.stop_max_distance_m = 100.0;
  r.stop_max_time_s = 15.0;
  r.stop_max_speed_m_s = 0.15;

  VehicleParams vp;
  SensorNoiseConfig sc;
  AutoFollowConfig af;
  af.target_speed_m_s = 18.0;
  af.max_accel_m_s2 = 9.0;
  OrchestratorConfig oc;
  oc.dynamics_backend = "open-car-dynamics";
  oc.seed = 42;
  oc.drive_mode = DriveMode::AutoFollow;

  Orchestrator o1(t, r, vp, sc, af, oc);
  Orchestrator o2(t, r, vp, sc, af, oc);
  assert(o1.dynamics_backend_name() == "open-car-dynamics");

  StepOutput s1{}, s2{};
  double max_vx = 0.0;
  for (int i = 0; i < 400 && !o1.is_done(); ++i) {
    s1 = o1.step();
    s2 = o2.step();
    assert(std::isfinite(s1.ground_truth.pose.x));
    assert(std::isfinite(s1.ground_truth.pose.y));
    assert(s1.ground_truth.pose.x == s2.ground_truth.pose.x);
    assert(s1.ground_truth.wheels.rl_rad_s == s2.ground_truth.wheels.rl_rad_s);
    max_vx = std::max(max_vx, s1.ground_truth.vx);
  }
  assert(o1.is_done());
  assert(s1.race.status == RaceStatus::Finished);
  assert(s1.race.cones_hit == 0);
  assert(max_vx > 12.0);
  std::cout << "[PASS] TUMFTM Open-Car-Dynamics double-track 75m accel: "
            << s1.race.elapsed_time << " s (peak " << max_vx << " m/s, bit-exact)\n";
}
#endif

#ifdef FSDW_ENABLE_CHRONO
void test_chrono_vehicle_backend() {
  const auto backends = available_dynamics_backends();
  assert(std::find(backends.begin(), backends.end(), "chrono-vehicle") != backends.end());

  Track t = make_accel_track();
  DisciplineRules r;
  r.discipline = "acceleration";
  r.laps = 1;
  r.stop_required = true;
  r.stop_max_distance_m = 100.0;
  r.stop_max_time_s = 15.0;
  r.stop_max_speed_m_s = 0.15;

  VehicleParams vp;
  SensorNoiseConfig sc;
  AutoFollowConfig af;
  af.target_speed_m_s = 18.0;
  af.max_accel_m_s2 = 9.0;
  OrchestratorConfig oc;
  oc.dynamics_backend = "chrono-vehicle";
  oc.seed = 42;
  oc.drive_mode = DriveMode::AutoFollow;

  Orchestrator o1(t, r, vp, sc, af, oc);
  Orchestrator o2(t, r, vp, sc, af, oc);
  assert(o1.dynamics_backend_name() == "chrono-vehicle");

  StepOutput s1{}, s2{};
  double max_vx = 0.0;
  double max_rl_omega = 0.0;
  for (int i = 0; i < 450 && !o1.is_done(); ++i) {
    s1 = o1.step();
    s2 = o2.step();
    assert(std::isfinite(s1.ground_truth.pose.x));
    assert(std::isfinite(s1.ground_truth.pose.y));
    assert(std::isfinite(s1.ground_truth.pose.z));
    assert(s1.ground_truth.pose.x == s2.ground_truth.pose.x);
    assert(s1.ground_truth.wheels.rl_rad_s == s2.ground_truth.wheels.rl_rad_s);
    max_vx = std::max(max_vx, s1.ground_truth.vx);
    max_rl_omega = std::max(max_rl_omega, s1.ground_truth.wheels.rl_rad_s);
  }
  assert(o1.is_done());
  assert(s1.race.status == RaceStatus::Finished);
  assert(s1.race.cones_hit == 0);
  assert(max_vx > 12.0);
  assert(max_rl_omega > 50.0);

  // Verify left-turn steering sign & multi-body suspension roll response.
  auto model = create_vehicle_model("chrono-vehicle", vp);
  model->reset(Pose6Dof{});
  ControlCommand turn_cmd{};
  turn_cmd.longitudinal_mode = LongitudinalMode::Acceleration;
  turn_cmd.acceleration = 4.0;
  turn_cmd.steering_angle = 0.22;  // +rad = left turn (+Y, +yaw)
  VehicleDynamicsState st{};
  double max_abs_roll = 0.0;
  for (int i = 0; i < 1500; ++i) {
    st = model->step(turn_cmd, 0.001);
    max_abs_roll = std::max(max_abs_roll, std::abs(st.pose.roll));
  }
  assert(st.wheels.steering_angle > 0.14);
  assert(st.yaw_rate > 0.3);
  assert(st.pose.y > 0.3);
  assert(max_abs_roll > 1e-4);

  std::cout << "[PASS] Project Chrono multi-body 75m accel: " << s1.race.elapsed_time
            << " s (peak " << max_vx << " m/s, steer=" << st.wheels.steering_angle
            << " rad, max_roll=" << max_abs_roll << " rad, bit-exact)\n";
}
#endif

void test_lidar_raycaster_and_toppled_cones() {
  LidarConfig cfg;
  cfg.num_rings = 24;
  cfg.azimuth_steps = 360;
  cfg.range_noise_std_m = 0.0;
  LidarRaycaster lidar(cfg, 123);

  std::vector<Cone> cones = {
      {1, 6.0, 1.5, 0.0, ConeColor::Blue, false},
      {2, 6.0, -1.5, 0.0, ConeColor::Yellow, false},
      {3, 8.0, 0.0, 0.0, ConeColor::OrangeLarge, false},
  };
  Pose6Dof pose{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

  lidar.begin_scan(1.0);
  for (int i = 0; i < 10; ++i) {
    lidar.cast_slice(pose, cones, 1.0 + i * 0.005, i, 10);
  }
  const auto& pts = lidar.points();
  assert(!pts.empty());

  int cone1_hits = 0, cone3_hits = 0, ground_hits = 0;
  float max_cone3_z = -1.0f;
  float max_stripe_intensity = 0.0f;
  float min_t = 999.0f, max_t = -1.0f;
  for (const auto& p : pts) {
    min_t = std::min(min_t, p.t);
    max_t = std::max(max_t, p.t);
    if (p.cone_id == 1) cone1_hits++;
    if (p.cone_id == 3) {
      cone3_hits++;
      max_cone3_z = std::max(max_cone3_z, p.z + static_cast<float>(cfg.extrinsics.z));
      max_stripe_intensity = std::max(max_stripe_intensity, p.intensity);
    }
    if (p.cone_id == -1) ground_hits++;
  }
  assert(cone1_hits >= 5);
  assert(cone3_hits >= 8);
  assert(ground_hits >= 50);
  assert(max_cone3_z > 0.35f);           // Upright large cone is 0.505 m tall
  assert(max_stripe_intensity > 180.0f); // Retro-reflective stripe hit
  assert(max_t > min_t);                 // Motion-distortion per-point t increases across sweep

  // Knock cone 3 over and verify LiDAR immediately sees reduced height (< 0.16 m)
  cones[2].knocked_over = true;
  lidar.begin_scan(2.0);
  lidar.cast_slice(pose, cones, 2.0, 0, 1);
  float knocked_max_z = -1.0f;
  for (const auto& p : lidar.points()) {
    if (p.cone_id == 3) {
      knocked_max_z = std::max(knocked_max_z, p.z + static_cast<float>(cfg.extrinsics.z));
    }
  }
  assert(knocked_max_z > 0.0f && knocked_max_z < 0.16f);
  std::cout << "[PASS] Headless 3D LiDAR ray-caster (" << pts.size()
            << " pts, cone hits, stripe intensity, per-point t, toppled cone sync)\n";
}

void test_lidar_wall_obstacle_and_occlusion() {
  LidarConfig cfg;
  cfg.num_rings = 24;
  cfg.azimuth_steps = 360;
  cfg.range_noise_std_m = 0.0;
  LidarRaycaster lidar(cfg, 456);

  // Wall at x=10.0, y=0.0, thickness 0.4 m (along X), width 4.0 m (along Y), height 2.0 m.
  // Front face of wall is at x = 9.8 m -> range from LiDAR (at x=1.65 m) is 8.15 m.
  StaticObstacle wall;
  wall.id = 0;
  wall.name = "test_wall";
  wall.kind = "wall";
  wall.x = 10.0;
  wall.y = 0.0;
  wall.z = 0.0;
  wall.yaw = 0.0;
  wall.length_x = 0.4;
  wall.width_y = 4.0;
  wall.height_z = 2.0;
  wall.reflectivity = 110.0f;

  std::vector<Cone> cones = {
      {1, 6.0, 0.0, 0.0, ConeColor::Blue, false},    // in front of wall -> visible
      {2, 14.0, 0.0, 0.0, ConeColor::Yellow, false}, // directly behind wall -> occluded
      {3, 14.0, 3.5, 0.0, ConeColor::Blue, false},   // beside wall -> visible
  };
  Pose6Dof pose{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

  lidar.begin_scan(1.0);
  lidar.cast_slice(pose, cones, 1.0, 0, 1, {wall});

  int wall_hits = 0, c1_hits = 0, c2_hits = 0, c3_hits = 0;
  double min_wall_x = 1e9, max_wall_x = -1e9;
  for (const auto& p : lidar.points()) {
    if (p.cone_id == -2) {
      wall_hits++;
      const double wx = p.x + cfg.extrinsics.x;
      min_wall_x = std::min(min_wall_x, wx);
      max_wall_x = std::max(max_wall_x, wx);
    } else if (p.cone_id == 1) {
      c1_hits++;
    } else if (p.cone_id == 2) {
      c2_hits++;
    } else if (p.cone_id == 3) {
      c3_hits++;
    }
  }
  assert(wall_hits >= 100);
  assert(std::abs(min_wall_x - 9.8) < 0.02);
  assert(std::abs(max_wall_x - 9.8) < 0.02);
  assert(c1_hits >= 8);
  assert(c2_hits == 0);  // Completely occluded by the wall
  assert(c3_hits >= 1);  // Unoccluded cone beside the wall (1 deg az spacing at 14.4 m)
  std::cout << "[PASS] 3D LiDAR wall obstacle (" << wall_hits
            << " wall hits at x=9.80 m, cone behind wall occluded: " << c2_hits << " hits)\n";
}

void test_wall_obstacle_collision_triggers_emergency() {
  Track t = make_accel_track();
  // Overhead gantry at x=5.0, z=2.3 m (car must pass cleanly underneath)
  StaticObstacle gantry;
  gantry.id = 10;
  gantry.name = "start_gantry_beam";
  gantry.kind = "barrier";
  gantry.x = 5.0;
  gantry.y = 0.0;
  gantry.z = 2.3;
  gantry.yaw = 0.0;
  gantry.length_x = 0.4;
  gantry.width_y = 5.0;
  gantry.height_z = 0.5;
  t.obstacles.push_back(gantry);

  // Ground concrete wall across track at x=12.0, z=0.0 (must trigger ObstacleCollision + Emergency!)
  StaticObstacle wall;
  wall.id = 11;
  wall.name = "concrete_wall";
  wall.kind = "wall";
  wall.x = 12.0;
  wall.y = 0.0;
  wall.z = 0.0;
  wall.yaw = 0.0;
  wall.length_x = 0.5;
  wall.width_y = 4.0;
  wall.height_z = 1.6;
  t.obstacles.push_back(wall);

  DisciplineRules r;
  r.discipline = "acceleration";
  r.laps = 1;
  VehicleParams vp;
  SensorNoiseConfig sc;
  AutoFollowConfig af;
  OrchestratorConfig oc;
  oc.drive_mode = DriveMode::Manual;
  oc.start_immediately = true;
  oc.seed = 9;

  Orchestrator orch(t, r, vp, sc, af, oc);
  ControlCommand cmd;
  cmd.longitudinal_mode = LongitudinalMode::Acceleration;
  cmd.acceleration = 6.0;

  bool saw_collision = false;
  bool passed_under_gantry = false;
  for (int i = 0; i < 80; ++i) {
    cmd.stamp = orch.sim_time();
    auto out = orch.step(cmd);
    if (out.ground_truth.pose.x > 6.0 && out.race.status == RaceStatus::Running) {
      passed_under_gantry = true;
    }
    for (const auto& ev : out.new_events) {
      if (ev.type == RaceEventType::ObstacleCollision && ev.cone_id == 11) {
        saw_collision = true;
      }
    }
    if (orch.is_done()) break;
  }
  assert(passed_under_gantry);
  assert(saw_collision);
  assert(orch.race_summary().status == RaceStatus::Emergency);
  assert(orch.race_summary().as_state == AsState::Emergency);
  assert(orch.race_summary().ebs_state == EbsState::Activated);
  std::cout << "[PASS] 2D OBB wall collision triggers ObstacleCollision + AS_EMERGENCY + EBS_ACTIVATED\n";
}

}  // namespace

int main() {
  test_as_ready_dwell_rule();
  test_scoring_formulas();
  test_determinism_and_auto_follow_accel();
  test_lidar_raycaster_and_toppled_cones();
  test_lidar_wall_obstacle_and_occlusion();
  test_wall_obstacle_collision_triggers_emergency();
#ifdef FSDW_ENABLE_OCD
  test_open_car_dynamics_backend();
#endif
#ifdef FSDW_ENABLE_CHRONO
  test_chrono_vehicle_backend();
#endif
  return 0;
}
