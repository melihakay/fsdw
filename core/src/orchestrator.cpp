#include "fsdw_core/orchestrator.hpp"

#include <algorithm>
#include <cmath>

namespace fsdw {

Orchestrator::Orchestrator(
    const Track& track,
    const DisciplineRules& rules,
    const VehicleParams& vehicle_params,
    const SensorNoiseConfig& sensor_cfg,
    const AutoFollowConfig& auto_follow_cfg,
    const OrchestratorConfig& orch_cfg)
    : track_(track),
      rules_(rules),
      cfg_(orch_cfg),
      vehicle_(create_vehicle_model(orch_cfg.dynamics_backend, vehicle_params)),
      race_(track, rules),
      auto_follow_(track, auto_follow_cfg),
      sensors_(sensor_cfg, orch_cfg.seed),
      lidar_(orch_cfg.lidar, orch_cfg.seed ^ 0x9E3779B97F4A7C15ULL) {
  steer_delay_steps_ = static_cast<size_t>(std::llround((orch_cfg.steering_delay_ms * 1e-3) / orch_cfg.dynamics_dt_s));
  drive_delay_steps_ = static_cast<size_t>(std::llround((orch_cfg.drive_delay_ms * 1e-3) / orch_cfg.dynamics_dt_s));
  brake_delay_steps_ = static_cast<size_t>(std::llround((orch_cfg.brake_delay_ms * 1e-3) / orch_cfg.dynamics_dt_s));
  reset(orch_cfg.seed);
}

void Orchestrator::reset(uint64_t seed) {
  cfg_.seed = seed;
  sim_time_ = 0.0;
  step_count_ = 0;
  deadline_misses_ = 0;
  last_valid_cmd_ = ControlCommand{};

  vehicle_->reset(track_.start_pose);
  race_.reset(cfg_.start_immediately);
  auto_follow_.reset();
  sensors_.reset(seed);
  lidar_.reset(seed ^ 0x9E3779B97F4A7C15ULL);

  steer_delay_q_.assign(steer_delay_steps_, 0.0);
  drive_delay_q_.assign(drive_delay_steps_, 0.0);
  brake_delay_q_.assign(brake_delay_steps_, 0.0);
}

void Orchestrator::set_drive_mode(DriveMode mode) {
  cfg_.drive_mode = mode;
}

void Orchestrator::set_perception_mode(PerceptionMode mode) {
  cfg_.perception_mode = mode;
}

void Orchestrator::set_target_speed(double target_speed_m_s, double max_lateral_accel_m_s2) {
  auto_follow_.set_target_speed(target_speed_m_s, max_lateral_accel_m_s2);
}

ControlCommand Orchestrator::apply_actuation_delays(const ControlCommand& raw) {
  ControlCommand delayed = raw;
  if (steer_delay_steps_ > 0) {
    steer_delay_q_.push_back(raw.steering_angle);
    delayed.steering_angle = steer_delay_q_.front();
    steer_delay_q_.pop_front();
  }
  if (drive_delay_steps_ > 0) {
    const double val = (raw.longitudinal_mode == LongitudinalMode::Acceleration)
                           ? raw.acceleration
                           : raw.drive_torque;
    drive_delay_q_.push_back(val);
    const double dval = drive_delay_q_.front();
    drive_delay_q_.pop_front();
    if (raw.longitudinal_mode == LongitudinalMode::Acceleration) {
      delayed.acceleration = dval;
    } else {
      delayed.drive_torque = dval;
    }
  }
  if (brake_delay_steps_ > 0) {
    brake_delay_q_.push_back(raw.brake);
    delayed.brake = brake_delay_q_.front();
    brake_delay_q_.pop_front();
  }
  return delayed;
}

StepOutput Orchestrator::step(const std::optional<ControlCommand>& stack_cmd) {
  StepOutput out{};
  const auto current_race = race_.summary();
  const bool request_stop = race_.waiting_for_stop() ||
                            current_race.status == RaceStatus::Finished ||
                            current_race.status == RaceStatus::Dnf ||
                            current_race.status == RaceStatus::Emergency;

  ControlCommand raw_cmd{};
  if (cfg_.drive_mode == DriveMode::AutoFollow) {
    raw_cmd = auto_follow_.compute(vehicle_->state(), sim_time_, request_stop);
  } else if (cfg_.drive_mode == DriveMode::Autonomous) {
    if (stack_cmd.has_value()) {
      raw_cmd = *stack_cmd;
      last_valid_cmd_ = raw_cmd;
    } else {
      raw_cmd = last_valid_cmd_;
      deadline_misses_++;
      out.deadline_missed = true;
      race_.log_deadline_miss(sim_time_);
    }
  } else {
    raw_cmd = stack_cmd.value_or(last_valid_cmd_);
  }

  // Substep 1 kHz dynamics + race control + inertial sensor bias drift
  const int substeps = std::max(1, static_cast<int>(std::llround(cfg_.control_dt_s / cfg_.dynamics_dt_s)));
  const bool ranked = (cfg_.drive_mode == DriveMode::Autonomous &&
                       cfg_.perception_mode == PerceptionMode::Raw);

  ControlCommand last_delayed{};
  lidar_.begin_scan(sim_time_);
  for (int i = 0; i < substeps; ++i) {
    last_delayed = apply_actuation_delays(raw_cmd);
    if (race_.summary().ebs_state == EbsState::Activated) {
      last_delayed.acceleration = -12.0;
      last_delayed.drive_torque = 0.0;
      last_delayed.brake = 1.0;
    }
    const auto& x = vehicle_->step(last_delayed, cfg_.dynamics_dt_s);
    race_.update(x, cfg_.dynamics_dt_s, ranked);
    sensors_.update_substep(x, cfg_.dynamics_dt_s);
    lidar_.cast_slice(x.pose, race_.live_cones(), x.time, i, substeps, track_.obstacles);
  }

  sim_time_ = vehicle_->state().time;
  step_count_++;

  out.sim_time = sim_time_;
  out.step_count = step_count_;
  out.ground_truth = vehicle_->state();
  out.applied_command = last_delayed;
  out.imu = sensors_.sample_imu(out.ground_truth);
  out.gnss = sensors_.sample_gnss(out.ground_truth);
  out.mock_cones = sensors_.sample_mock_cones(out.ground_truth, race_.live_cones());
  out.race = race_.summary();
  out.new_events = race_.drain_events();
  out.new_laps = race_.drain_laps();
  return out;
}

bool Orchestrator::is_done() const {
  const auto st = race_.summary().status;
  return st == RaceStatus::Finished || st == RaceStatus::Dnf || st == RaceStatus::Emergency;
}

}  // namespace fsdw
