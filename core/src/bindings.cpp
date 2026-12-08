#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "fsdw_core/orchestrator.hpp"

namespace py = pybind11;
using namespace fsdw;

PYBIND11_MODULE(_fsdw_core, m) {
  m.doc() = "FSD Workbench headless C++20 simulation core (dynamics, race control, sensors, auto-follow)";

  py::enum_<ClockMode>(m, "ClockMode")
      .value("STEP_SYNCED", ClockMode::StepSynced)
      .value("PACED", ClockMode::Paced)
      .value("REALTIME", ClockMode::Realtime);

  py::enum_<DriveMode>(m, "DriveMode")
      .value("MANUAL", DriveMode::Manual)
      .value("AUTO_FOLLOW", DriveMode::AutoFollow)
      .value("AUTONOMOUS", DriveMode::Autonomous);

  py::enum_<PerceptionMode>(m, "PerceptionMode")
      .value("RAW", PerceptionMode::Raw)
      .value("MOCK_PERCEPTION", PerceptionMode::MockPerception)
      .value("MOCK_STATE", PerceptionMode::MockState);

  py::enum_<AsState>(m, "AsState")
      .value("UNKNOWN", AsState::Unknown)
      .value("AS_OFF", AsState::Off)
      .value("AS_READY", AsState::Ready)
      .value("AS_DRIVING", AsState::Driving)
      .value("AS_EMERGENCY", AsState::Emergency)
      .value("AS_FINISHED", AsState::Finished);

  py::enum_<EbsState>(m, "EbsState")
      .value("UNKNOWN", EbsState::Unknown)
      .value("UNAVAILABLE", EbsState::Unavailable)
      .value("ARMED", EbsState::Armed)
      .value("ACTIVATED", EbsState::Activated);

  py::enum_<ConeColor>(m, "ConeColor")
      .value("UNKNOWN", ConeColor::Unknown)
      .value("BLUE", ConeColor::Blue)
      .value("YELLOW", ConeColor::Yellow)
      .value("ORANGE_SMALL", ConeColor::OrangeSmall)
      .value("ORANGE_LARGE", ConeColor::OrangeLarge);

  py::enum_<RaceStatus>(m, "RaceStatus")
      .value("IDLE", RaceStatus::Idle)
      .value("ARMED", RaceStatus::Armed)
      .value("RUNNING", RaceStatus::Running)
      .value("FINISHED", RaceStatus::Finished)
      .value("DNF", RaceStatus::Dnf)
      .value("EMERGENCY", RaceStatus::Emergency);

  py::enum_<RaceEventType>(m, "RaceEventType")
      .value("UNKNOWN", RaceEventType::Unknown)
      .value("START", RaceEventType::Start)
      .value("LAP_COMPLETE", RaceEventType::LapComplete)
      .value("SECTOR_COMPLETE", RaceEventType::SectorComplete)
      .value("CONE_HIT", RaceEventType::ConeHit)
      .value("OFF_COURSE", RaceEventType::OffCourse)
      .value("FINISH", RaceEventType::Finish)
      .value("DNF", RaceEventType::Dnf)
      .value("EMERGENCY", RaceEventType::Emergency)
      .value("FAULT_INJECTED", RaceEventType::FaultInjected)
      .value("DEADLINE_MISS", RaceEventType::DeadlineMiss)
      .value("AS_STATE_CHANGE", RaceEventType::AsStateChange)
      .value("OBSTACLE_COLLISION", RaceEventType::ObstacleCollision);

  py::enum_<LongitudinalMode>(m, "LongitudinalMode")
      .value("ACCELERATION", LongitudinalMode::Acceleration)
      .value("TORQUE", LongitudinalMode::Torque);

  py::class_<Vec2>(m, "Vec2")
      .def(py::init<>())
      .def(py::init<double, double>())
      .def_readwrite("x", &Vec2::x)
      .def_readwrite("y", &Vec2::y);

  py::class_<Vec3>(m, "Vec3")
      .def(py::init<>())
      .def(py::init<double, double, double>())
      .def_readwrite("x", &Vec3::x)
      .def_readwrite("y", &Vec3::y)
      .def_readwrite("z", &Vec3::z);

  py::class_<Pose6Dof>(m, "Pose6Dof")
      .def(py::init<>())
      .def_readwrite("x", &Pose6Dof::x)
      .def_readwrite("y", &Pose6Dof::y)
      .def_readwrite("z", &Pose6Dof::z)
      .def_readwrite("roll", &Pose6Dof::roll)
      .def_readwrite("pitch", &Pose6Dof::pitch)
      .def_readwrite("yaw", &Pose6Dof::yaw);

  py::class_<ControlCommand>(m, "ControlCommand")
      .def(py::init<>())
      .def_readwrite("stamp", &ControlCommand::stamp)
      .def_readwrite("steering_angle", &ControlCommand::steering_angle)
      .def_readwrite("steering_angle_velocity", &ControlCommand::steering_angle_velocity)
      .def_readwrite("longitudinal_mode", &ControlCommand::longitudinal_mode)
      .def_readwrite("acceleration", &ControlCommand::acceleration)
      .def_readwrite("drive_torque", &ControlCommand::drive_torque)
      .def_readwrite("brake", &ControlCommand::brake);

  py::class_<WheelStates>(m, "WheelStates")
      .def(py::init<>())
      .def_readwrite("fl_rad_s", &WheelStates::fl_rad_s)
      .def_readwrite("fr_rad_s", &WheelStates::fr_rad_s)
      .def_readwrite("rl_rad_s", &WheelStates::rl_rad_s)
      .def_readwrite("rr_rad_s", &WheelStates::rr_rad_s)
      .def_readwrite("steering_angle", &WheelStates::steering_angle)
      .def_readwrite("motor_torque", &WheelStates::motor_torque);

  py::class_<VehicleDynamicsState>(m, "VehicleDynamicsState")
      .def(py::init<>())
      .def_readwrite("time", &VehicleDynamicsState::time)
      .def_readwrite("pose", &VehicleDynamicsState::pose)
      .def_readwrite("vx", &VehicleDynamicsState::vx)
      .def_readwrite("vy", &VehicleDynamicsState::vy)
      .def_readwrite("yaw_rate", &VehicleDynamicsState::yaw_rate)
      .def_readwrite("ax", &VehicleDynamicsState::ax)
      .def_readwrite("ay", &VehicleDynamicsState::ay)
      .def_readwrite("az", &VehicleDynamicsState::az)
      .def_readwrite("roll_rate", &VehicleDynamicsState::roll_rate)
      .def_readwrite("pitch_rate", &VehicleDynamicsState::pitch_rate)
      .def_readwrite("wheels", &VehicleDynamicsState::wheels);

  py::class_<Cone>(m, "Cone")
      .def(py::init<>())
      .def_readwrite("id", &Cone::id)
      .def_readwrite("x", &Cone::x)
      .def_readwrite("y", &Cone::y)
      .def_readwrite("z", &Cone::z)
      .def_readwrite("roll", &Cone::roll)
      .def_readwrite("pitch", &Cone::pitch)
      .def_readwrite("yaw", &Cone::yaw)
      .def_readwrite("vx", &Cone::vx)
      .def_readwrite("vy", &Cone::vy)
      .def_readwrite("color", &Cone::color)
      .def_readwrite("knocked_over", &Cone::knocked_over)
      .def_readwrite("dragged", &Cone::dragged)
      .def_readwrite("drag_local_x", &Cone::drag_local_x)
      .def_readwrite("drag_local_y", &Cone::drag_local_y)
      .def_readwrite("drag_local_z", &Cone::drag_local_z);

  py::class_<TimingLine>(m, "TimingLine")
      .def(py::init<>())
      .def_readwrite("name", &TimingLine::name)
      .def_readwrite("role", &TimingLine::role)
      .def_readwrite("p1", &TimingLine::p1)
      .def_readwrite("p2", &TimingLine::p2);

  py::class_<StaticObstacle>(m, "StaticObstacle")
      .def(py::init<>())
      .def_readwrite("id", &StaticObstacle::id)
      .def_readwrite("name", &StaticObstacle::name)
      .def_readwrite("kind", &StaticObstacle::kind)
      .def_readwrite("x", &StaticObstacle::x)
      .def_readwrite("y", &StaticObstacle::y)
      .def_readwrite("z", &StaticObstacle::z)
      .def_readwrite("yaw", &StaticObstacle::yaw)
      .def_readwrite("length_x", &StaticObstacle::length_x)
      .def_readwrite("width_y", &StaticObstacle::width_y)
      .def_readwrite("height_z", &StaticObstacle::height_z)
      .def_readwrite("reflectivity", &StaticObstacle::reflectivity)
      .def_readwrite("collidable", &StaticObstacle::collidable);

  py::class_<Track>(m, "Track")
      .def(py::init<>())
      .def_readwrite("name", &Track::name)
      .def_readwrite("discipline", &Track::discipline)
      .def_readwrite("closed_loop", &Track::closed_loop)
      .def_readwrite("start_pose", &Track::start_pose)
      .def_readwrite("timing_lines", &Track::timing_lines)
      .def_readwrite("cones", &Track::cones)
      .def_readwrite("centerline", &Track::centerline)
      .def_readwrite("obstacles", &Track::obstacles);

  py::class_<ScoringConfig>(m, "ScoringConfig")
      .def(py::init<>())
      .def_readwrite("formula", &ScoringConfig::formula)
      .def_readwrite("max_points", &ScoringConfig::max_points)
      .def_readwrite("p_min_ratio", &ScoringConfig::p_min_ratio)
      .def_readwrite("t_max_factor", &ScoringConfig::t_max_factor)
      .def_readwrite("per_lap_bonus_points", &ScoringConfig::per_lap_bonus_points)
      .def_readwrite("unsafe_stop_is_dq", &ScoringConfig::unsafe_stop_is_dq)
      .def_readwrite("unsafe_stop_penalty_points", &ScoringConfig::unsafe_stop_penalty_points)
      .def_readwrite("reference_t_min_s", &ScoringConfig::reference_t_min_s);

  py::class_<DisciplineRules>(m, "DisciplineRules")
      .def(py::init<>())
      .def_readwrite("discipline", &DisciplineRules::discipline)
      .def_readwrite("laps", &DisciplineRules::laps)
      .def_readwrite("separate_exploration_lap", &DisciplineRules::separate_exploration_lap)
      .def_readwrite("cone_hit_penalty_s", &DisciplineRules::cone_hit_penalty_s)
      .def_readwrite("off_course_penalty_s", &DisciplineRules::off_course_penalty_s)
      .def_readwrite("off_course_is_dnf", &DisciplineRules::off_course_is_dnf)
      .def_readwrite("dnf_timeout_s", &DisciplineRules::dnf_timeout_s)
      .def_readwrite("stop_required", &DisciplineRules::stop_required)
      .def_readwrite("stop_max_distance_m", &DisciplineRules::stop_max_distance_m)
      .def_readwrite("stop_max_time_s", &DisciplineRules::stop_max_time_s)
      .def_readwrite("stop_max_speed_m_s", &DisciplineRules::stop_max_speed_m_s)
      .def_readwrite("small_cone_radius_m", &DisciplineRules::small_cone_radius_m)
      .def_readwrite("large_cone_radius_m", &DisciplineRules::large_cone_radius_m)
      .def_readwrite("min_ready_dwell_s", &DisciplineRules::min_ready_dwell_s)
      .def_readwrite("max_ebs_reaction_ms", &DisciplineRules::max_ebs_reaction_ms)
      .def_readwrite("vehicle_length_m", &DisciplineRules::vehicle_length_m)
      .def_readwrite("vehicle_width_m", &DisciplineRules::vehicle_width_m)
      .def_readwrite("wheelbase_m", &DisciplineRules::wheelbase_m)
      .def_readwrite("track_width_m", &DisciplineRules::track_width_m)
      .def_readwrite("track_half_width_m", &DisciplineRules::track_half_width_m)
      .def_readwrite("scoring", &DisciplineRules::scoring);

  py::class_<VehicleParams>(m, "VehicleParams")
      .def(py::init<>())
      .def_readwrite("mass_kg", &VehicleParams::mass_kg)
      .def_readwrite("iz_kg_m2", &VehicleParams::iz_kg_m2)
      .def_readwrite("wheelbase_m", &VehicleParams::wheelbase_m)
      .def_readwrite("lf_m", &VehicleParams::lf_m)
      .def_readwrite("lr_m", &VehicleParams::lr_m)
      .def_readwrite("track_width_m", &VehicleParams::track_width_m)
      .def_readwrite("cog_height_m", &VehicleParams::cog_height_m)
      .def_readwrite("wheel_radius_m", &VehicleParams::wheel_radius_m)
      .def_readwrite("length_m", &VehicleParams::length_m)
      .def_readwrite("width_m", &VehicleParams::width_m)
      .def_readwrite("max_steering_angle_rad", &VehicleParams::max_steering_angle_rad)
      .def_readwrite("max_steering_rate_rad_s", &VehicleParams::max_steering_rate_rad_s)
      .def_readwrite("max_accel_m_s2", &VehicleParams::max_accel_m_s2)
      .def_readwrite("max_decel_m_s2", &VehicleParams::max_decel_m_s2)
      .def_readwrite("max_drive_torque_nm", &VehicleParams::max_drive_torque_nm)
      .def_readwrite("max_speed_m_s", &VehicleParams::max_speed_m_s)
      .def_readwrite("drag_coeff_area", &VehicleParams::drag_coeff_area)
      .def_readwrite("downforce_coeff_area", &VehicleParams::downforce_coeff_area)
      .def_readwrite("rolling_resistance", &VehicleParams::rolling_resistance)
      .def_readwrite("pacejka_b", &VehicleParams::pacejka_b)
      .def_readwrite("pacejka_c", &VehicleParams::pacejka_c)
      .def_readwrite("pacejka_d", &VehicleParams::pacejka_d)
      .def_readwrite("pacejka_e", &VehicleParams::pacejka_e);

  py::class_<SensorNoiseConfig>(m, "SensorNoiseConfig")
      .def(py::init<>())
      .def_readwrite("gyro_arw", &SensorNoiseConfig::gyro_arw)
      .def_readwrite("gyro_bias_rw", &SensorNoiseConfig::gyro_bias_rw)
      .def_readwrite("accel_vrw", &SensorNoiseConfig::accel_vrw)
      .def_readwrite("accel_bias_rw", &SensorNoiseConfig::accel_bias_rw)
      .def_readwrite("gnss_lever_arm", &SensorNoiseConfig::gnss_lever_arm);

  py::class_<AutoFollowConfig>(m, "AutoFollowConfig")
      .def(py::init<>())
      .def_readwrite("target_speed_m_s", &AutoFollowConfig::target_speed_m_s)
      .def_readwrite("max_lateral_accel_m_s2", &AutoFollowConfig::max_lateral_accel_m_s2)
      .def_readwrite("max_accel_m_s2", &AutoFollowConfig::max_accel_m_s2)
      .def_readwrite("max_decel_m_s2", &AutoFollowConfig::max_decel_m_s2)
      .def_readwrite("max_steering_rad", &AutoFollowConfig::max_steering_rad)
      .def_readwrite("wheelbase_m", &AutoFollowConfig::wheelbase_m)
      .def_readwrite("lateral_offset_m", &AutoFollowConfig::lateral_offset_m)
      .def_readwrite("stop_at_end", &AutoFollowConfig::stop_at_end);

  py::class_<LidarPoint>(m, "LidarPoint")
      .def_readonly("x", &LidarPoint::x)
      .def_readonly("y", &LidarPoint::y)
      .def_readonly("z", &LidarPoint::z)
      .def_readonly("intensity", &LidarPoint::intensity)
      .def_readonly("t", &LidarPoint::t)
      .def_readonly("ring", &LidarPoint::ring)
      .def_readonly("cone_id", &LidarPoint::cone_id);

  py::class_<LidarConfig>(m, "LidarConfig")
      .def(py::init<>())
      .def_readwrite("enabled", &LidarConfig::enabled)
      .def_readwrite("model", &LidarConfig::model)
      .def_readwrite("extrinsics", &LidarConfig::extrinsics)
      .def_readwrite("num_rings", &LidarConfig::num_rings)
      .def_readwrite("azimuth_steps", &LidarConfig::azimuth_steps)
      .def_readwrite("v_fov_min_rad", &LidarConfig::v_fov_min_rad)
      .def_readwrite("v_fov_max_rad", &LidarConfig::v_fov_max_rad)
      .def_readwrite("h_fov_min_rad", &LidarConfig::h_fov_min_rad)
      .def_readwrite("h_fov_max_rad", &LidarConfig::h_fov_max_rad)
      .def_readwrite("min_range_m", &LidarConfig::min_range_m)
      .def_readwrite("max_range_m", &LidarConfig::max_range_m)
      .def_readwrite("range_noise_std_m", &LidarConfig::range_noise_std_m)
      .def_readwrite("dropout_prob", &LidarConfig::dropout_prob)
      .def_readwrite("rain_clutter_prob", &LidarConfig::rain_clutter_prob);

  py::class_<OrchestratorConfig>(m, "OrchestratorConfig")
      .def(py::init<>())
      .def_readwrite("dynamics_backend", &OrchestratorConfig::dynamics_backend)
      .def_readwrite("clock_mode", &OrchestratorConfig::clock_mode)
      .def_readwrite("drive_mode", &OrchestratorConfig::drive_mode)
      .def_readwrite("perception_mode", &OrchestratorConfig::perception_mode)
      .def_readwrite("control_dt_s", &OrchestratorConfig::control_dt_s)
      .def_readwrite("dynamics_dt_s", &OrchestratorConfig::dynamics_dt_s)
      .def_readwrite("steering_delay_ms", &OrchestratorConfig::steering_delay_ms)
      .def_readwrite("brake_delay_ms", &OrchestratorConfig::brake_delay_ms)
      .def_readwrite("drive_delay_ms", &OrchestratorConfig::drive_delay_ms)
      .def_readwrite("seed", &OrchestratorConfig::seed)
      .def_readwrite("start_immediately", &OrchestratorConfig::start_immediately)
      .def_readwrite("lidar", &OrchestratorConfig::lidar);

  py::class_<RaceEvent>(m, "RaceEvent")
      .def_readonly("time", &RaceEvent::time)
      .def_readonly("type", &RaceEvent::type)
      .def_readonly("cone_id", &RaceEvent::cone_id)
      .def_readonly("penalty_seconds", &RaceEvent::penalty_seconds)
      .def_readonly("location", &RaceEvent::location)
      .def_readonly("details", &RaceEvent::details);

  py::class_<LapResult>(m, "LapResult")
      .def_readonly("lap_number", &LapResult::lap_number)
      .def_readonly("is_exploration_lap", &LapResult::is_exploration_lap)
      .def_readonly("lap_time", &LapResult::lap_time)
      .def_readonly("sector_times", &LapResult::sector_times)
      .def_readonly("cones_hit", &LapResult::cones_hit)
      .def_readonly("off_course_count", &LapResult::off_course_count)
      .def_readonly("penalty_time", &LapResult::penalty_time)
      .def_readonly("valid", &LapResult::valid);

  py::class_<RaceSummary>(m, "RaceSummary")
      .def_readonly("status", &RaceSummary::status)
      .def_readonly("as_state", &RaceSummary::as_state)
      .def_readonly("ebs_state", &RaceSummary::ebs_state)
      .def_readonly("current_lap", &RaceSummary::current_lap)
      .def_readonly("total_laps", &RaceSummary::total_laps)
      .def_readonly("elapsed_time", &RaceSummary::elapsed_time)
      .def_readonly("current_lap_time", &RaceSummary::current_lap_time)
      .def_readonly("cones_hit", &RaceSummary::cones_hit)
      .def_readonly("off_course_count", &RaceSummary::off_course_count)
      .def_readonly("penalty_time", &RaceSummary::penalty_time)
      .def_readonly("corrected_time", &RaceSummary::corrected_time)
      .def_readonly("score", &RaceSummary::score)
      .def_readonly("progress", &RaceSummary::progress)
      .def_readonly("stopped_cleanly", &RaceSummary::stopped_cleanly);

  py::class_<ImuMeasurement>(m, "ImuMeasurement")
      .def_readonly("time", &ImuMeasurement::time)
      .def_readonly("linear_acceleration", &ImuMeasurement::linear_acceleration)
      .def_readonly("angular_velocity", &ImuMeasurement::angular_velocity);

  py::class_<GnssMeasurement>(m, "GnssMeasurement")
      .def_readonly("time", &GnssMeasurement::time)
      .def_readonly("x", &GnssMeasurement::x)
      .def_readonly("y", &GnssMeasurement::y)
      .def_readonly("z", &GnssMeasurement::z)
      .def_readonly("vx", &GnssMeasurement::vx)
      .def_readonly("vy", &GnssMeasurement::vy)
      .def_readonly("heading", &GnssMeasurement::heading)
      .def_readonly("rtk_status", &GnssMeasurement::rtk_status);

  py::class_<DetectedCone>(m, "DetectedCone")
      .def_readonly("id", &DetectedCone::id)
      .def_readonly("color", &DetectedCone::color)
      .def_readonly("x", &DetectedCone::x)
      .def_readonly("y", &DetectedCone::y)
      .def_readonly("z", &DetectedCone::z)
      .def_readonly("confidence", &DetectedCone::confidence);

  py::class_<StepOutput>(m, "StepOutput")
      .def_readonly("sim_time", &StepOutput::sim_time)
      .def_readonly("step_count", &StepOutput::step_count)
      .def_readonly("ground_truth", &StepOutput::ground_truth)
      .def_readonly("applied_command", &StepOutput::applied_command)
      .def_readonly("imu", &StepOutput::imu)
      .def_readonly("gnss", &StepOutput::gnss)
      .def_readonly("mock_cones", &StepOutput::mock_cones)
      .def_readonly("race", &StepOutput::race)
      .def_readonly("new_events", &StepOutput::new_events)
      .def_readonly("new_laps", &StepOutput::new_laps)
      .def_readonly("deadline_missed", &StepOutput::deadline_missed);

  py::class_<Orchestrator>(m, "Orchestrator")
      .def(py::init<const Track&, const DisciplineRules&, const VehicleParams&,
                    const SensorNoiseConfig&, const AutoFollowConfig&, const OrchestratorConfig&>())
      .def("reset", &Orchestrator::reset)
      .def("set_drive_mode", &Orchestrator::set_drive_mode)
      .def("set_perception_mode", &Orchestrator::set_perception_mode)
      .def("set_target_speed", &Orchestrator::set_target_speed,
           py::arg("target_speed_m_s"), py::arg("max_lateral_accel_m_s2") = 0.0)
      .def("step", &Orchestrator::step, py::arg("stack_cmd") = std::nullopt)
      .def("is_done", &Orchestrator::is_done)
      .def("sim_time", &Orchestrator::sim_time)
      .def("step_count", &Orchestrator::step_count)
      .def("deadline_misses", &Orchestrator::deadline_misses)
      .def("dynamics_backend_name", &Orchestrator::dynamics_backend_name)
      .def("live_cones", &Orchestrator::live_cones)
      .def("lidar_points", &Orchestrator::lidar_points)
      .def("lidar_pointcloud2_bytes", [](const Orchestrator& o) {
        return py::bytes(o.lidar_pointcloud2_bytes());
      })
      .def("race_summary", &Orchestrator::race_summary);

  m.def("available_dynamics_backends", &available_dynamics_backends,
        "List compiled vehicle dynamics backends.");
}
