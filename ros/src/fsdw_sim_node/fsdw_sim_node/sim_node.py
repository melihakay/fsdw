"""ROS 2 simulator bridge node wrapping C++20 _fsdw_core and fsdw_msgs."""

from __future__ import annotations

import json
import math
import os
import sys
import time
from pathlib import Path
from typing import Any

import rclpy
from builtin_interfaces.msg import Time as RosTime
from fsdw_msgs.msg import (
    AsStatus,
    Cone,
    ConeArray,
    ControlCommand,
    EcuState,
    GnssHeading,
    GnssStatus,
    LapResult,
    ManualCommand,
    Mission,
    RaceEvent,
    RaceState,
    SimStatus,
    SteeringAngle,
    VehicleState,
    WheelSpeeds,
)
from fsdw_msgs.srv import ResetSim, SetDriveMode, SetPerceptionMode, SetTargetSpeed
from geometry_msgs.msg import (
    Point,
    PoseStamped,
    Quaternion,
    TransformStamped,
    TwistWithCovarianceStamped,
)
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu, NavSatFix, PointCloud2, PointField
from std_msgs.msg import Header
from std_srvs.srv import SetBool, Trigger
from tf2_msgs.msg import TFMessage


def _ensure_fsdw_paths() -> Path:
    repo = Path(os.environ.get("FSDW_REPO_ROOT", Path(__file__).resolve().parents[4]))
    for sub in ("cli", "core/build"):
        p = repo / sub
        if p.exists() and str(p) not in sys.path:
            sys.path.insert(0, str(p))
    return repo


def _euler_to_quat(roll: float, pitch: float, yaw: float) -> Quaternion:
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    q = Quaternion()
    q.w = cr * cp * cy + sr * sp * sy
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    return q


def _to_ros_time(seconds: float) -> RosTime:
    ns = int(round(max(0.0, seconds) * 1e9))
    t = RosTime()
    t.sec = ns // 1_000_000_000
    t.nanosec = ns % 1_000_000_000
    return t


def _stamp_key(t: RosTime) -> tuple[int, int]:
    return (int(t.sec), int(t.nanosec))


class FsdwSimNode(Node):
    def __init__(self) -> None:
        super().__init__("fsdw_sim_node")
        self._repo = _ensure_fsdw_paths()

        from fsdw.runner import _import_core, load_rules, load_track, load_vehicle_profile

        self._core = _import_core()

        # Parameters
        self.declare_parameter("track", str(self._repo / "spec/examples/track_trackdrive.yaml"))
        self.declare_parameter("rules", str(self._repo / "spec/examples/rules_fsg_2026.yaml"))
        self.declare_parameter("profile", str(self._repo / "spec/examples/vehicle_profile.yaml"))
        self.declare_parameter("drive_mode", "autonomous")  # manual | auto_follow | autonomous
        self.declare_parameter("perception_mode", "mock_perception")  # raw | mock_perception | mock_state
        self.declare_parameter("clock_mode", "step_synced")  # step_synced | paced
        self.declare_parameter("seed", 7)
        self.declare_parameter("laps_override", 0)  # 0 = use rules YAML default
        self.declare_parameter("max_sim_time_s", 120.0)
        self.declare_parameter("step_timeout_s", 1.5)
        self.declare_parameter("target_speed", 12.0)
        self.declare_parameter("max_lat_accel", 7.5)
        self.declare_parameter("benchmark_mode", True)
        self.declare_parameter("enable_lidar", True)
        self.declare_parameter("dynamics_backend", "")
        self.declare_parameter("summary_out", "")
        self.declare_parameter("enable_carla", False)
        self.declare_parameter("carla_host", "127.0.0.1")
        self.declare_parameter("carla_port", 2000)
        self.declare_parameter("carla_map", "EmptyMap")
        self.declare_parameter("carla_weather", "ClearNoon")
        self.declare_parameter("carla_width", 1280)
        self.declare_parameter("carla_height", 720)
        self.declare_parameter("carla_baseline_m", 0.24)
        self.declare_parameter("carla_fov_deg", 90.0)
        self.declare_parameter("carla_transport", "compressed")  # compressed | raw | both
        self.declare_parameter("carla_jpeg_quality", 85)
        self.declare_parameter("carla_stride", 1)
        self.declare_parameter("ecu_spec", "")  # e.g. tcp://127.0.0.1:9700 or wheelie.ecu:make_ecu_plugin
        self.declare_parameter("ecu_dbc", "")
        self.declare_parameter("ecu_forward_ros_cmd", False)
        self.declare_parameter("ecu_res_go_time_s", 0.0)

        track_path = Path(self.get_parameter("track").value)
        rules_path = Path(self.get_parameter("rules").value)
        profile_path = Path(self.get_parameter("profile").value)
        self._drive_mode_str = str(self.get_parameter("drive_mode").value)
        self._perc_mode_str = str(self.get_parameter("perception_mode").value)
        self._clock_mode_str = str(self.get_parameter("clock_mode").value)
        self._seed = int(self.get_parameter("seed").value)
        laps_override = int(self.get_parameter("laps_override").value)
        self._max_sim_time_s = float(self.get_parameter("max_sim_time_s").value)
        self._step_timeout_s = float(self.get_parameter("step_timeout_s").value)
        self._target_speed = float(self.get_parameter("target_speed").value)
        self._max_lat_accel = float(self.get_parameter("max_lat_accel").value)
        self._benchmark_mode = bool(self.get_parameter("benchmark_mode").value)
        self._enable_lidar = bool(self.get_parameter("enable_lidar").value)
        dynamics_override = str(self.get_parameter("dynamics_backend").value)
        self._summary_out = str(self.get_parameter("summary_out").value)
        self._enable_carla = bool(self.get_parameter("enable_carla").value)
        self._carla_transport = str(self.get_parameter("carla_transport").value).lower()
        self._carla_jpeg_quality = int(self.get_parameter("carla_jpeg_quality").value)
        self._carla_stride = max(1, int(self.get_parameter("carla_stride").value))
        self._carla_bridge: Any = None
        self._carla_cam_pubs: dict[str, dict[str, Any]] = {}
        self._carla_frames_published = 0
        self._ecu_spec = str(self.get_parameter("ecu_spec").value).strip()
        self._ecu_dbc_path = str(self.get_parameter("ecu_dbc").value).strip()
        self._ecu_forward_ros_cmd = bool(self.get_parameter("ecu_forward_ros_cmd").value)
        self._ecu_res_go_time_s = float(self.get_parameter("ecu_res_go_time_s").value)
        self._ecu_link: Any = None
        self._ecu_dbc: Any = None
        self._last_ecu_act: Any = None
        self._ecu_hb = 0

        self._track, self._track_raw = load_track(self._core, track_path)
        self._discipline = self._track_raw["discipline"]
        self._rules, self._rules_raw = load_rules(self._core, rules_path, self._discipline)
        if laps_override > 0:
            self._rules.laps = laps_override
        self._vp, self._sensor_cfg, self._profile_raw = load_vehicle_profile(self._core, profile_path)

        af = self._core.AutoFollowConfig()
        af.target_speed_m_s = self._target_speed
        af.max_lateral_accel_m_s2 = self._max_lat_accel
        af.max_accel_m_s2 = self._vp.max_accel_m_s2
        af.max_decel_m_s2 = self._vp.max_decel_m_s2
        af.max_steering_rad = self._vp.max_steering_angle_rad
        af.wheelbase_m = self._vp.wheelbase_m

        self._oc = self._core.OrchestratorConfig()
        self._oc.dynamics_backend = dynamics_override or self._profile_raw["dynamics"]["backend"]
        self._oc.clock_mode = self._parse_clock_mode(self._clock_mode_str)
        self._oc.drive_mode = self._parse_drive_mode(self._drive_mode_str)
        self._oc.perception_mode = self._parse_perc_mode(self._perc_mode_str)
        self._oc.steering_delay_ms = float(self._profile_raw["actuation"]["steering_delay_ms"])
        self._oc.brake_delay_ms = float(self._profile_raw["actuation"]["brake_delay_ms"])
        self._oc.drive_delay_ms = float(self._profile_raw["actuation"].get("drive_delay_ms", 15.0))
        self._oc.seed = self._seed
        self._oc.start_immediately = True
        self._oc.lidar.enabled = self._enable_lidar
        for s in self._profile_raw.get("sensors", []):
            if s["type"] == "lidar" and "extrinsics" in s:
                ext = s["extrinsics"]
                pose = self._core.Pose6Dof()
                pose.x = float(ext["x"])
                pose.y = float(ext["y"])
                pose.z = float(ext["z"])
                pose.roll = float(ext["roll"])
                pose.pitch = float(ext["pitch"])
                pose.yaw = float(ext["yaw"])
                self._oc.lidar.extrinsics = pose
                break

        self._orch = self._core.Orchestrator(
            self._track, self._rules, self._vp, self._sensor_cfg, af, self._oc
        )
        self._paused = False
        self._stop_requested = False

        # QoS profiles matching spec/topics.md
        qos_sensor = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        qos_cmd = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        qos_rel = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        qos_state = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        qos_events = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
        )

        # Publishers
        self._pub_clock = self.create_publisher(Clock, "/clock", qos_rel)
        self._pub_tf_static = self.create_publisher(TFMessage, "/tf_static", qos_state)
        self._pub_lidar = self.create_publisher(PointCloud2, "/fsdw/sensors/lidar_main/points", qos_sensor)
        self._pub_imu = self.create_publisher(Imu, "/fsdw/sensors/imu_main/data", qos_sensor)
        self._lidar_fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
            PointField(name="t", offset=16, datatype=PointField.FLOAT32, count=1),
            PointField(name="ring", offset=20, datatype=PointField.UINT16, count=1),
        ]
        self._pub_gnss_fix = self.create_publisher(NavSatFix, "/fsdw/sensors/gnss_main/fix", qos_sensor)
        self._pub_gnss_vel = self.create_publisher(
            TwistWithCovarianceStamped, "/fsdw/sensors/gnss_main/velocity", qos_sensor
        )
        self._pub_gnss_hdg = self.create_publisher(GnssHeading, "/fsdw/sensors/gnss_main/heading", qos_sensor)
        self._pub_gnss_status = self.create_publisher(GnssStatus, "/fsdw/sensors/gnss_main/status", qos_sensor)
        self._pub_wheels = self.create_publisher(WheelSpeeds, "/fsdw/vehicle/wheel_speeds", qos_sensor)
        self._pub_steer = self.create_publisher(SteeringAngle, "/fsdw/vehicle/steering_angle", qos_sensor)
        self._pub_veh_state = self.create_publisher(VehicleState, "/fsdw/vehicle/state", qos_state)
        self._pub_mission = self.create_publisher(Mission, "/fsdw/mission/state", qos_state)

        self._pub_mock_cones = self.create_publisher(ConeArray, "/fsdw/mock/perception/cones", qos_rel)
        self._pub_mock_odom = self.create_publisher(Odometry, "/fsdw/mock/estimation/odometry", qos_rel)
        self._pub_mock_map = self.create_publisher(ConeArray, "/fsdw/mock/mapping/cones", qos_rel)

        self._pub_gt_odom = self.create_publisher(Odometry, "/fsdw/ground_truth/odometry", qos_rel)
        self._pub_gt_cones = self.create_publisher(ConeArray, "/fsdw/ground_truth/cones", qos_rel)
        self._pub_gt_cl = self.create_publisher(NavPath, "/fsdw/ground_truth/track/centerline", qos_state)

        self._pub_race_state = self.create_publisher(RaceState, "/fsdw/race/state", qos_state)
        self._pub_race_events = self.create_publisher(RaceEvent, "/fsdw/race/events", qos_events)
        self._pub_race_laps = self.create_publisher(LapResult, "/fsdw/race/laps", qos_events)
        self._pub_sim_status = self.create_publisher(SimStatus, "/fsdw/sim/status", qos_state)
        self._pub_ecu_state = self.create_publisher(EcuState, "/fsdw/ecu/state", qos_state)

        # Subscriptions
        self._pending_cmds: dict[tuple[int, int], ControlCommand] = {}
        self._latest_cmd: ControlCommand | None = None
        self._latest_manual: ManualCommand | None = None
        self._latest_as_status: AsStatus | None = None

        self.create_subscription(ControlCommand, "/fsdw/control/command", self._on_control_cmd, qos_cmd)
        self.create_subscription(AsStatus, "/fsdw/as/status", self._on_as_status, qos_state)
        self.create_subscription(ManualCommand, "/fsdw/sim/manual_command", self._on_manual_cmd, qos_cmd)

        # Services
        self.create_service(SetDriveMode, "/fsdw/sim/set_drive_mode", self._srv_set_drive_mode)
        self.create_service(SetPerceptionMode, "/fsdw/sim/set_perception_mode", self._srv_set_perception_mode)
        self.create_service(SetTargetSpeed, "/fsdw/sim/set_target_speed", self._srv_set_target_speed)
        self.create_service(ResetSim, "/fsdw/sim/reset", self._srv_reset)
        self.create_service(SetBool, "/fsdw/sim/pause", self._srv_pause)
        self.create_service(Trigger, "/fsdw/sim/stop", self._srv_stop)

        if self._enable_carla:
            self._init_carla_bridge(qos_sensor)

        self._publish_static_tf()
        self._publish_gt_centerline()

        if self._ecu_spec:
            from fsdw.plugins import load_ecu_link

            dbc_p = Path(self._ecu_dbc_path) if self._ecu_dbc_path else (self._repo / "spec/examples/can/fsg_reference.dbc")
            self._ecu_link, self._ecu_dbc = load_ecu_link(self._ecu_spec, default_dbc_path=dbc_p)
            self._ecu_link.reset()
            self.get_logger().info(
                f"ECU plant link connected: spec={self._ecu_spec} forward_ros_cmd={self._ecu_forward_ros_cmd}"
            )

    def _init_carla_bridge(self, qos_sensor: QoSProfile) -> None:
        from fsdw.carla_bridge import (
            CarlaBridgeConfig,
            CarlaLockstepBridge,
            default_stereo_rig,
            pinhole_camera_info_dict,
        )

        width = int(self.get_parameter("carla_width").value)
        height = int(self.get_parameter("carla_height").value)
        baseline = float(self.get_parameter("carla_baseline_m").value)
        fov = float(self.get_parameter("carla_fov_deg").value)
        cams = default_stereo_rig(width=width, height=height, baseline_m=baseline, fov_deg=fov)

        cfg = CarlaBridgeConfig(
            host=str(self.get_parameter("carla_host").value),
            port=int(self.get_parameter("carla_port").value),
            map_name=str(self.get_parameter("carla_map").value),
            weather=str(self.get_parameter("carla_weather").value),
            fixed_delta_seconds=float(self._oc.control_dt_s),
            cameras=cams,
        )
        self._carla_bridge = CarlaLockstepBridge(cfg)
        scene = self._carla_bridge.setup_scene(self._track_raw)
        self.get_logger().info(
            f"CARLA 1.0 lockstep stereo bridge ready: map={scene['map']} cones={scene['cones_spawned']} "
            f"cams={scene['cameras']} {width}x{height} transport={self._carla_transport}"
        )

        for idx, spec in enumerate(cams):
            base_topic = f"/fsdw/sensors/{spec.name}"
            info_dict = pinhole_camera_info_dict(spec, baseline_offset_m=(baseline if idx == 1 else 0.0))
            entry: dict[str, Any] = {
                "spec": spec,
                "info_dict": info_dict,
                "pub_info": self.create_publisher(CameraInfo, f"{base_topic}/camera_info", qos_sensor),
                "pub_comp": None,
                "pub_raw": None,
            }
            if self._carla_transport in ("compressed", "both"):
                entry["pub_comp"] = self.create_publisher(
                    CompressedImage, f"{base_topic}/image_raw/compressed", qos_sensor
                )
            if self._carla_transport in ("raw", "both"):
                entry["pub_raw"] = self.create_publisher(Image, f"{base_topic}/image_raw", qos_sensor)
            self._carla_cam_pubs[spec.name] = entry

    def _publish_carla_cameras(self, gt: Any, stamp: RosTime) -> None:
        if self._carla_bridge is None:
            return
        if (int(self._orch.step_count()) % self._carla_stride) != 0:
            return
        from fsdw.carla_bridge import carla_bgra_to_jpeg, carla_bgra_to_rgb24

        frames = self._carla_bridge.step_pose(
            gt.pose.x,
            gt.pose.y,
            gt.pose.z,
            gt.pose.roll,
            gt.pose.pitch,
            gt.pose.yaw,
            live_cones=self._orch.live_cones(),
        )
        for cam_name, img in frames.items():
            entry = self._carla_cam_pubs.get(cam_name)
            if entry is None:
                continue
            # Per ROS 2 REP-103, Image/CompressedImage/CameraInfo use the optical frame
            hdr = Header(stamp=stamp, frame_id=f"{cam_name}_optical")
            idict = entry["info_dict"]
            ci = CameraInfo()
            ci.header = hdr
            ci.width = idict["width"]
            ci.height = idict["height"]
            ci.distortion_model = idict["distortion_model"]
            ci.d = idict["d"]
            ci.k = idict["k"]
            ci.r = idict["r"]
            ci.p = idict["p"]
            entry["pub_info"].publish(ci)

            if entry["pub_comp"] is not None:
                cm = CompressedImage()
                cm.header = hdr
                cm.format = "jpeg"
                cm.data = carla_bgra_to_jpeg(img.raw_data, img.width, img.height, quality=self._carla_jpeg_quality)
                entry["pub_comp"].publish(cm)

            if entry["pub_raw"] is not None:
                rm = Image()
                rm.header = hdr
                rm.width = int(img.width)
                rm.height = int(img.height)
                rm.encoding = "rgb8"
                rm.is_bigendian = 0
                rm.step = int(img.width) * 3
                rm.data = carla_bgra_to_rgb24(img.raw_data, img.width, img.height)
                entry["pub_raw"].publish(rm)

        self._carla_frames_published += 1
        self._publish_mission(0.0)

    def _parse_clock_mode(self, s: str) -> Any:
        return {
            "step_synced": self._core.ClockMode.STEP_SYNCED,
            "paced": self._core.ClockMode.PACED,
            "realtime": self._core.ClockMode.REALTIME,
        }[s]

    def _parse_drive_mode(self, s: str) -> Any:
        return {
            "manual": self._core.DriveMode.MANUAL,
            "auto_follow": self._core.DriveMode.AUTO_FOLLOW,
            "autonomous": self._core.DriveMode.AUTONOMOUS,
        }[s]

    def _parse_perc_mode(self, s: str) -> Any:
        return {
            "raw": self._core.PerceptionMode.RAW,
            "mock_perception": self._core.PerceptionMode.MOCK_PERCEPTION,
            "mock_state": self._core.PerceptionMode.MOCK_STATE,
        }[s]

    def _on_control_cmd(self, msg: ControlCommand) -> None:
        self._latest_cmd = msg
        self._pending_cmds[_stamp_key(msg.header.stamp)] = msg

    def _on_as_status(self, msg: AsStatus) -> None:
        self._latest_as_status = msg

    def _on_manual_cmd(self, msg: ManualCommand) -> None:
        self._latest_manual = msg

    def _srv_set_drive_mode(self, req: SetDriveMode.Request, res: SetDriveMode.Response) -> SetDriveMode.Response:
        mapping = {
            SetDriveMode.Request.DRIVE_MANUAL: ("manual", self._core.DriveMode.MANUAL),
            SetDriveMode.Request.DRIVE_AUTO_FOLLOW: ("auto_follow", self._core.DriveMode.AUTO_FOLLOW),
            SetDriveMode.Request.DRIVE_AUTONOMOUS: ("autonomous", self._core.DriveMode.AUTONOMOUS),
        }
        if req.mode not in mapping:
            res.success = False
            res.message = f"Unknown drive mode {req.mode}"
            return res
        self._drive_mode_str, enum_val = mapping[req.mode]
        self._orch.set_drive_mode(enum_val)
        res.success = True
        res.message = f"drive_mode={self._drive_mode_str}"
        return res

    def _srv_set_perception_mode(
        self, req: SetPerceptionMode.Request, res: SetPerceptionMode.Response
    ) -> SetPerceptionMode.Response:
        mapping = {
            SetPerceptionMode.Request.PERCEPTION_RAW: ("raw", self._core.PerceptionMode.RAW),
            SetPerceptionMode.Request.PERCEPTION_MOCK_PERCEPTION: (
                "mock_perception",
                self._core.PerceptionMode.MOCK_PERCEPTION,
            ),
            SetPerceptionMode.Request.PERCEPTION_MOCK_STATE: (
                "mock_state",
                self._core.PerceptionMode.MOCK_STATE,
            ),
        }
        if req.mode not in mapping:
            res.success = False
            res.message = f"Unknown perception mode {req.mode}"
            return res
        self._perc_mode_str, enum_val = mapping[req.mode]
        self._orch.set_perception_mode(enum_val)
        res.success = True
        res.message = f"perception_mode={self._perc_mode_str}"
        return res

    def _srv_set_target_speed(
        self, req: SetTargetSpeed.Request, res: SetTargetSpeed.Response
    ) -> SetTargetSpeed.Response:
        self._target_speed = max(0.0, float(req.target_speed))
        if req.max_lateral_accel > 0.0:
            self._max_lat_accel = float(req.max_lateral_accel)
        self._orch.set_target_speed(self._target_speed, self._max_lat_accel)
        res.success = True
        res.message = f"target_speed={self._target_speed:.2f}"
        return res

    def _srv_reset(self, req: ResetSim.Request, res: ResetSim.Response) -> ResetSim.Response:
        if req.has_seed:
            self._seed = int(req.seed)
        self._orch.reset(self._seed)
        self._pending_cmds.clear()
        res.success = True
        res.message = f"reset seed={self._seed}"
        return res

    def _srv_pause(self, req: SetBool.Request, res: SetBool.Response) -> SetBool.Response:
        self._paused = bool(req.data)
        res.success = True
        res.message = f"paused={self._paused}"
        return res

    def _srv_stop(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self._stop_requested = True
        res.success = True
        res.message = "stop requested"
        return res

    def _publish_static_tf(self) -> None:
        tf_msg = TFMessage()
        stamp = _to_ros_time(0.0)
        for s in self._profile_raw.get("sensors", []):
            ext = s.get("extrinsics")
            if not ext:
                continue
            ts = TransformStamped()
            ts.header.stamp = stamp
            ts.header.frame_id = "base_link"
            ts.child_frame_id = s["name"]
            ts.transform.translation.x = float(ext["x"])
            ts.transform.translation.y = float(ext["y"])
            ts.transform.translation.z = float(ext["z"])
            ts.transform.rotation = _euler_to_quat(
                float(ext["roll"]), float(ext["pitch"]), float(ext["yaw"])
            )
            tf_msg.transforms.append(ts)

        # Publish CARLA stereo camera + REP-103 optical frames atomically in /tf_static
        if self._carla_cam_pubs:
            from fsdw.carla_bridge import camera_spec_to_ros_extrinsics

            for cam_name, entry in self._carla_cam_pubs.items():
                ext = camera_spec_to_ros_extrinsics(entry["spec"])
                ts_link = TransformStamped()
                ts_link.header.stamp = _to_ros_time(0.0)
                ts_link.header.frame_id = "base_link"
                ts_link.child_frame_id = cam_name
                ts_link.transform.translation.x = ext["x"]
                ts_link.transform.translation.y = ext["y"]
                ts_link.transform.translation.z = ext["z"]
                ts_link.transform.rotation = _euler_to_quat(ext["roll"], ext["pitch"], ext["yaw"])
                tf_msg.transforms.append(ts_link)

                # REP-103 optical frame: +Z fwd, +X right, +Y down => q = (-0.5, 0.5, -0.5, 0.5)
                ts_opt = TransformStamped()
                ts_opt.header.stamp = _to_ros_time(0.0)
                ts_opt.header.frame_id = cam_name
                ts_opt.child_frame_id = f"{cam_name}_optical"
                ts_opt.transform.rotation = Quaternion(x=-0.5, y=0.5, z=-0.5, w=0.5)
                tf_msg.transforms.append(ts_opt)

        if tf_msg.transforms:
            self._pub_tf_static.publish(tf_msg)

    def _publish_gt_centerline(self) -> None:
        path = NavPath()
        path.header.stamp = _to_ros_time(0.0)
        path.header.frame_id = "map"
        for p in self._track_raw.get("centerline", []):
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = float(p["x"])
            ps.pose.position.y = float(p["y"])
            path.poses.append(ps)
        self._pub_gt_cl.publish(path)

    def _publish_mission(self, sim_t: float) -> None:
        disc_map = {
            "acceleration": Mission.MISSION_ACCELERATION,
            "skidpad": Mission.MISSION_SKIDPAD,
            "autocross": Mission.MISSION_AUTOCROSS,
            "trackdrive": Mission.MISSION_TRACKDRIVE,
            "ebs_test": Mission.MISSION_EBS_TEST,
            "inspection": Mission.MISSION_INSPECTION,
            "manual": Mission.MISSION_MANUAL,
        }
        m = Mission()
        m.header = Header(stamp=_to_ros_time(sim_t), frame_id="base_link")
        m.mission = disc_map.get(self._discipline, Mission.MISSION_NONE)
        m.go_signal = True
        self._pub_mission.publish(m)

    def check_benchmark_isolation(self) -> None:
        if not self._benchmark_mode:
            return
        forbidden_prefixes = ("/fsdw/ground_truth/", "/fsdw/race/")
        for topic_name, _ in self.get_topic_names_and_types():
            if not topic_name.startswith(forbidden_prefixes):
                continue
            for info in self.get_subscriptions_info_by_topic(topic_name):
                if info.node_name not in ("fsdw_sim_node", "rosbag2_recorder"):
                    raise RuntimeError(
                        f"Benchmark isolation violation: node '{info.node_name}' subscribed to '{topic_name}'"
                    )

    def _publish_step_sensors(self, step_out: Any, stamp: RosTime) -> None:
        clk = Clock()
        clk.clock = stamp
        self._pub_clock.publish(clk)

        gt = step_out.ground_truth
        # Publish IMU, GNSS, and vehicle signals first so timestamp-synced stacks receive them
        # before the perception trigger (LiDAR PointCloud2 / mock cones).
        # IMU
        imu = Imu()
        imu.header = Header(stamp=stamp, frame_id="imu_main")
        imu.linear_acceleration.x = step_out.imu.linear_acceleration.x
        imu.linear_acceleration.y = step_out.imu.linear_acceleration.y
        imu.linear_acceleration.z = step_out.imu.linear_acceleration.z
        imu.angular_velocity.x = step_out.imu.angular_velocity.x
        imu.angular_velocity.y = step_out.imu.angular_velocity.y
        imu.angular_velocity.z = step_out.imu.angular_velocity.z
        self._pub_imu.publish(imu)

        # GNSS
        vel = TwistWithCovarianceStamped()
        vel.header = Header(stamp=stamp, frame_id="gnss_main")
        vel.twist.twist.linear.x = step_out.gnss.vx
        vel.twist.twist.linear.y = step_out.gnss.vy
        self._pub_gnss_vel.publish(vel)

        hdg = GnssHeading()
        hdg.header = Header(stamp=stamp, frame_id="gnss_main")
        hdg.heading = step_out.gnss.heading
        hdg.valid = True
        self._pub_gnss_hdg.publish(hdg)

        gs = GnssStatus()
        gs.header = Header(stamp=stamp, frame_id="gnss_main")
        gs.rtk_status = int(step_out.gnss.rtk_status)
        gs.num_satellites = 16
        self._pub_gnss_status.publish(gs)

        # Vehicle signals
        ws = WheelSpeeds()
        ws.header = Header(stamp=stamp, frame_id="base_link")
        ws.fl = gt.wheels.fl_rad_s
        ws.fr = gt.wheels.fr_rad_s
        ws.rl = gt.wheels.rl_rad_s
        ws.rr = gt.wheels.rr_rad_s
        ws.valid = True
        self._pub_wheels.publish(ws)

        sa = SteeringAngle()
        sa.header = Header(stamp=stamp, frame_id="base_link")
        sa.steering_angle = gt.wheels.steering_angle
        sa.valid = True
        self._pub_steer.publish(sa)

        vs = VehicleState()
        vs.header = Header(stamp=stamp, frame_id="base_link")
        vs.as_state = int(step_out.race.as_state)
        vs.ebs_state = int(step_out.race.ebs_state)
        vs.asms_on = True
        vs.res_go = True
        vs.motor_torque = gt.wheels.motor_torque
        self._pub_veh_state.publish(vs)

        # Headless 3D LiDAR PointCloud2 (packed in C++20 for zero per-point Python overhead)
        if self._enable_lidar:
            raw_bytes = self._orch.lidar_pointcloud2_bytes()
            n_pts = len(raw_bytes) // 22
            pc = PointCloud2()
            pc.header = Header(stamp=stamp, frame_id="lidar_main")
            pc.height = 1
            pc.width = n_pts
            pc.fields = self._lidar_fields
            pc.is_bigendian = False
            pc.point_step = 22
            pc.row_step = len(raw_bytes)
            pc.is_dense = True
            pc.data = raw_bytes
            self._pub_lidar.publish(pc)

        # Optional CARLA 1.0 lockstep stereo RGB camera publishing
        if self._carla_bridge is not None:
            self._publish_carla_cameras(gt, stamp)

        # Ground truth odometry & cones
        gt_odom = Odometry()
        gt_odom.header = Header(stamp=stamp, frame_id="map")
        gt_odom.child_frame_id = "gt_base_link"
        gt_odom.pose.pose.position = Point(x=gt.pose.x, y=gt.pose.y, z=gt.pose.z)
        gt_odom.pose.pose.orientation = _euler_to_quat(gt.pose.roll, gt.pose.pitch, gt.pose.yaw)
        gt_odom.twist.twist.linear.x = gt.vx
        gt_odom.twist.twist.linear.y = gt.vy
        gt_odom.twist.twist.angular.z = gt.yaw_rate
        self._pub_gt_odom.publish(gt_odom)

        gt_cones = ConeArray()
        gt_cones.header = Header(stamp=stamp, frame_id="map")
        for c in self._orch.live_cones():
            cm = Cone()
            cm.id = int(c.id)
            cm.color = int(c.color)
            cm.color_confidence = 1.0
            cm.detection_confidence = 1.0
            cm.position = Point(x=c.x, y=c.y, z=c.z)
            cm.knocked_over = bool(c.knocked_over)
            gt_cones.cones.append(cm)
        self._pub_gt_cones.publish(gt_cones)

        # Mock modes
        if self._perc_mode_str == "mock_perception":
            mc = ConeArray()
            mc.header = Header(stamp=stamp, frame_id="base_link")
            for d in step_out.mock_cones:
                cm = Cone()
                cm.id = int(d.id)
                cm.color = int(d.color)
                cm.color_confidence = float(d.confidence)
                cm.detection_confidence = float(d.confidence)
                cm.position = Point(x=d.x, y=d.y, z=d.z)
                mc.cones.append(cm)
            self._pub_mock_cones.publish(mc)
        elif self._perc_mode_str == "mock_state":
            mo = Odometry()
            mo.header = Header(stamp=stamp, frame_id="map")
            mo.child_frame_id = "base_link"
            mo.pose = gt_odom.pose
            mo.twist = gt_odom.twist
            self._pub_mock_odom.publish(mo)
            self._pub_mock_map.publish(gt_cones)

        # Race state, events, laps
        rs = RaceState()
        rs.header = Header(stamp=stamp, frame_id="map")
        rs.status = int(step_out.race.status)
        rs.current_lap = int(step_out.race.current_lap)
        rs.total_laps = int(step_out.race.total_laps)
        rs.elapsed_time = float(step_out.race.elapsed_time)
        rs.current_lap_time = float(step_out.race.current_lap_time)
        rs.cones_hit = int(step_out.race.cones_hit)
        rs.off_course_count = int(step_out.race.off_course_count)
        rs.penalty_time = float(step_out.race.penalty_time)
        rs.progress = float(step_out.race.progress)
        self._pub_race_state.publish(rs)

        for ev in step_out.new_events:
            re_msg = RaceEvent()
            re_msg.header = Header(stamp=_to_ros_time(ev.time), frame_id="map")
            re_msg.type = int(ev.type)
            re_msg.cone_id = int(ev.cone_id)
            re_msg.penalty_seconds = float(ev.penalty_seconds)
            re_msg.location = Point(x=ev.location.x, y=ev.location.y, z=ev.location.z)
            re_msg.details = ev.details
            self._pub_race_events.publish(re_msg)

        for lap in step_out.new_laps:
            lr = LapResult()
            lr.header = Header(stamp=stamp, frame_id="map")
            lr.lap_number = int(lap.lap_number)
            lr.is_exploration_lap = bool(lap.is_exploration_lap)
            lr.lap_time = float(lap.lap_time)
            lr.cones_hit = int(lap.cones_hit)
            lr.off_course_count = int(lap.off_course_count)
            lr.penalty_time = float(lap.penalty_time)
            lr.valid = bool(lap.valid)
            self._pub_race_laps.publish(lr)

        # Sim status
        ss = SimStatus()
        ss.header = Header(stamp=stamp, frame_id="map")
        ss.clock_mode = int(self._parse_clock_mode(self._clock_mode_str))
        ss.drive_mode = int(self._parse_drive_mode(self._drive_mode_str))
        ss.perception_mode = int(self._parse_perc_mode(self._perc_mode_str))
        ss.paused = self._paused
        ss.target_speed = self._target_speed
        ss.max_lateral_accel = self._max_lat_accel
        ss.step_count = int(self._orch.step_count())
        ss.deadline_misses = int(self._orch.deadline_misses())
        ss.track_name = self._track.name
        ss.seed = int(self._seed)
        self._pub_sim_status.publish(ss)

    def _ros_cmd_to_core(self, msg: ControlCommand) -> Any:
        cmd = self._core.ControlCommand()
        cmd.stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        cmd.steering_angle = float(msg.steering_angle)
        cmd.steering_angle_velocity = float(msg.steering_angle_velocity)
        cmd.longitudinal_mode = (
            self._core.LongitudinalMode.TORQUE
            if msg.longitudinal_mode == ControlCommand.LONGITUDINAL_TORQUE
            else self._core.LongitudinalMode.ACCELERATION
        )
        cmd.acceleration = float(msg.acceleration)
        cmd.drive_torque = float(msg.drive_torque)
        cmd.brake = float(msg.brake)
        return cmd

    def run_loop(self) -> dict[str, Any]:
        # Wait briefly for stack discovery in autonomous mode
        if self._drive_mode_str == "autonomous":
            wait_deadline = time.monotonic() + 5.0
            while time.monotonic() < wait_deadline and rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.05)
                if self.count_publishers("/fsdw/control/command") > 0:
                    break

        self.check_benchmark_isolation()

        max_steps = int(round(self._max_sim_time_s / self._oc.control_dt_s))
        # Bootstrap step 0 at rest so initial sensors/mock cones are published for the stack
        zero_cmd = self._core.ControlCommand()
        last_out = self._orch.step(zero_cmd)
        stamp = _to_ros_time(last_out.sim_time)
        self._publish_step_sensors(last_out, stamp)

        for _ in range(max_steps):
            if not rclpy.ok() or self._stop_requested or self._orch.is_done():
                break

            while self._paused and rclpy.ok() and not self._stop_requested:
                rclpy.spin_once(self, timeout_sec=0.05)

            stack_cmd = None
            if self._drive_mode_str == "autonomous":
                if self._clock_mode_str == "step_synced":
                    key = _stamp_key(stamp)
                    deadline = time.monotonic() + self._step_timeout_s
                    while key not in self._pending_cmds and time.monotonic() < deadline and rclpy.ok():
                        rclpy.spin_once(self, timeout_sec=0.002)
                    msg = self._pending_cmds.pop(key, None)
                    if msg is not None:
                        stack_cmd = self._ros_cmd_to_core(msg)
                else:
                    rclpy.spin_once(self, timeout_sec=0.0)
                    if self._latest_cmd is not None:
                        stack_cmd = self._ros_cmd_to_core(self._latest_cmd)
                    time.sleep(self._oc.control_dt_s)
            else:
                rclpy.spin_once(self, timeout_sec=0.0)

            if self._ecu_link is not None:
                from fsdw.ecu import PlantState, encode_stack_command_frame

                t_sim = float(self._orch.sim_time())
                lgt = last_out.ground_truth
                plant = PlantState(
                    sim_time_s=t_sim,
                    vx=float(lgt.vx),
                    vy=float(lgt.vy),
                    ax=float(last_out.imu.linear_acceleration.x),
                    ay=float(last_out.imu.linear_acceleration.y),
                    yaw_rate=float(lgt.yaw_rate),
                    steering_angle=float(lgt.wheels.steering_angle),
                    wheel_fl=float(lgt.wheels.fl_rad_s),
                    wheel_fr=float(lgt.wheels.fr_rad_s),
                    wheel_rl=float(lgt.wheels.rl_rad_s),
                    wheel_rr=float(lgt.wheels.rr_rad_s),
                    lap_counter=int(last_out.race.current_lap),
                    res_go=(t_sim >= self._ecu_res_go_time_s),
                )
                fwd_frames = None
                if self._ecu_forward_ros_cmd and stack_cmd is not None and self._ecu_dbc is not None:
                    as_fin = bool(self._latest_as_status.finished) if self._latest_as_status is not None else False
                    as_emg = bool(self._latest_as_status.emergency_request) if self._latest_as_status is not None else False
                    fwd_frames = [
                        encode_stack_command_frame(
                            self._ecu_dbc,
                            sim_time_s=t_sim,
                            steering_angle_rad=float(stack_cmd.steering_angle),
                            acceleration_m_s2=float(stack_cmd.acceleration),
                            heartbeat=self._ecu_hb,
                            as_ready=True,
                            as_finished=as_fin,
                            as_emergency=as_emg,
                        )
                    ]
                    self._ecu_hb = (self._ecu_hb + 1) % 16

                ecu_act = self._ecu_link.step(plant, stack_can_frames=fwd_frames)
                self._last_ecu_act = ecu_act

                # Publish canonical /fsdw/ecu/state mirror
                em = EcuState()
                em.header = Header(stamp=stamp, frame_id="base_link")
                em.as_state = int(ecu_act.as_state)
                em.ebs_state = int(ecu_act.ebs_state)
                em.watchdog_ok = bool(ecu_act.watchdog_ok)
                em.active_fault_mask = int(ecu_act.active_fault_mask)
                em.fault_summary = str(ecu_act.fault_summary)
                self._pub_ecu_state.publish(em)

                # Apply strictly the ECU-gated actuator command to _fsdw_core
                gated = self._core.ControlCommand()
                gated.stamp = t_sim
                gated.longitudinal_mode = self._core.LongitudinalMode.ACCELERATION
                gated.steering_angle = float(ecu_act.steering_angle_rad)
                gated.acceleration = float(ecu_act.acceleration_m_s2)
                stack_cmd = gated

            last_out = self._orch.step(stack_cmd)
            stamp = _to_ros_time(last_out.sim_time)
            self._publish_step_sensors(last_out, stamp)

        summary_obj = self._orch.race_summary()
        result = {
            "track": self._track.name,
            "discipline": self._discipline,
            "dynamics_backend": self._orch.dynamics_backend_name(),
            "perception_mode": self._perc_mode_str,
            "status": summary_obj.status.name,
            "as_state": summary_obj.as_state.name,
            "current_lap": int(summary_obj.current_lap),
            "total_laps": int(summary_obj.total_laps),
            "elapsed_time": float(summary_obj.elapsed_time),
            "cones_hit": int(summary_obj.cones_hit),
            "off_course_count": int(summary_obj.off_course_count),
            "penalty_time": float(summary_obj.penalty_time),
            "corrected_time": float(summary_obj.corrected_time),
            "score": float(summary_obj.score),
            "stopped_cleanly": bool(summary_obj.stopped_cleanly),
            "deadline_misses": int(self._orch.deadline_misses()),
            "steps": int(self._orch.step_count()),
            "carla_stereo_frames": int(self._carla_frames_published),
            "ecu": (
                {
                    "spec": self._ecu_spec,
                    "as_state": int(self._last_ecu_act.as_state),
                    "ebs_state": int(self._last_ecu_act.ebs_state),
                    "watchdog_ok": bool(self._last_ecu_act.watchdog_ok),
                    "fault_summary": str(self._last_ecu_act.fault_summary),
                    "rx_frames": int(self._last_ecu_act.rx_frames),
                    "tx_frames": int(self._last_ecu_act.tx_frames),
                }
                if self._last_ecu_act is not None
                else None
            ),
            "seed": int(self._seed),
        }
        self.get_logger().info(f"Run finished: {json.dumps(result)}")
        if self._summary_out:
            out_p = Path(self._summary_out)
            out_p.parent.mkdir(parents=True, exist_ok=True)
            out_p.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
        return result


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = FsdwSimNode()
    try:
        node.run_loop()
    finally:
        if node._ecu_link is not None:
            node._ecu_link.close()
        if node._carla_bridge is not None:
            node._carla_bridge.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
