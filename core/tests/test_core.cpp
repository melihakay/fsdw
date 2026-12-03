#include "fsw_core/orchestrator.hpp"

#include <cassert>
#include <cmath>
#include <iostream>

using namespace fsw;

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

}  // namespace

int main() {
  test_as_ready_dwell_rule();
  test_scoring_formulas();
  test_determinism_and_auto_follow_accel();
  return 0;
}
