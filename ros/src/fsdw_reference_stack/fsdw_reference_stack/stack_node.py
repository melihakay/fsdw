"""Minimal closed-loop Formula Student reference stack node.

Demonstrates the full /fsdw topic contract without touching ground truth:
  - Estimates speed & local odometry from /fsdw/vehicle/wheel_speeds and /fsdw/sensors/imu_main/data
  - Supports both `input_mode:=mock_perception` (/fsdw/mock/perception/cones) and
    `input_mode:=raw_lidar` (/fsdw/sensors/lidar_main/points -> ground removal,
    Euclidean clustering, height/intensity classification -> /fsdw/perception/cones)
  - Pairs blue (left) and yellow (right) cones into a local centerline (/fsdw/planning/path)
  - Self-counts laps from large orange timing gate cones (FSG D 8 rule: no external last-lap signal)
  - Drives with pure pursuit + curvature-limited PI speed control
  - Stamps /fsdw/control/command with incoming sensor stamp to satisfy step-synced mode
"""

from __future__ import annotations

import math
import struct

import rclpy
from fsdw_msgs.msg import AsStatus, Cone, ConeArray, ControlCommand, WheelSpeeds
from geometry_msgs.msg import Point, PoseStamped, Quaternion
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import Header


def _yaw_to_quat(yaw: float) -> Quaternion:
    q = Quaternion()
    q.w = math.cos(yaw * 0.5)
    q.z = math.sin(yaw * 0.5)
    return q


class ReferenceStackNode(Node):
    def __init__(self) -> None:
        super().__init__("fsdw_reference_stack")

        self.declare_parameter("input_mode", "mock_perception")  # mock_perception | raw_lidar
        self.declare_parameter("target_laps", 10)
        self.declare_parameter("target_speed", 10.0)
        self.declare_parameter("max_lat_accel", 6.5)
        self.declare_parameter("wheel_radius_m", 0.203)
        self.declare_parameter("wheelbase_m", 1.55)
        self.declare_parameter("half_track_width_m", 1.75)
        self.declare_parameter("lidar_x", 1.65)
        self.declare_parameter("lidar_y", 0.0)
        self.declare_parameter("lidar_z", 0.35)

        self._input_mode = str(self.get_parameter("input_mode").value)
        self._target_laps = int(self.get_parameter("target_laps").value)
        self._target_speed = float(self.get_parameter("target_speed").value)
        self._max_lat_accel = float(self.get_parameter("max_lat_accel").value)
        self._wheel_r = float(self.get_parameter("wheel_radius_m").value)
        self._wheelbase = float(self.get_parameter("wheelbase_m").value)
        self._half_w = float(self.get_parameter("half_track_width_m").value)
        self._lidar_x = float(self.get_parameter("lidar_x").value)
        self._lidar_y = float(self.get_parameter("lidar_y").value)
        self._lidar_z = float(self.get_parameter("lidar_z").value)

        # Internal dead-reckoning state (updated from wheel speeds + IMU yaw rate)
        self._speed = 0.0
        self._yaw_rate = 0.0
        self._odom_x = 0.0
        self._odom_y = 0.0
        self._odom_yaw = 0.0
        self._last_time: float | None = None
        self._dist_since_gate = 0.0

        # Self-counted lap tracking (via large orange start/finish gate cones)
        self._gate_started = False
        self._gate_armed = True
        self._laps_completed = 0
        self._braking_to_finish = False
        self._last_steer = 0.0

        # Exact-timestamp synchronization buffers so DDS callback ordering never causes drift
        self._wheels_by_stamp: dict[tuple[int, int], WheelSpeeds] = {}
        self._imu_by_stamp: dict[tuple[int, int], Imu] = {}
        self._perc_by_stamp: dict[tuple[int, int], ConeArray] = {}
        self._processed_stamps: set[tuple[int, int]] = set()

        qos_sensor = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        qos_rel = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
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
        qos_state = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Subscriptions (strictly allowed topics only — never /fsdw/ground_truth/* or /fsdw/race/*)
        self.create_subscription(WheelSpeeds, "/fsdw/vehicle/wheel_speeds", self._on_wheels, qos_sensor)
        self.create_subscription(Imu, "/fsdw/sensors/imu_main/data", self._on_imu, qos_sensor)
        if self._input_mode == "raw_lidar":
            self.create_subscription(PointCloud2, "/fsdw/sensors/lidar_main/points", self._on_lidar, qos_sensor)
        else:
            self.create_subscription(ConeArray, "/fsdw/mock/perception/cones", self._on_cones, qos_rel)

        # Publishers
        self._pub_cmd = self.create_publisher(ControlCommand, "/fsdw/control/command", qos_cmd)
        self._pub_status = self.create_publisher(AsStatus, "/fsdw/as/status", qos_state)
        self._pub_odom = self.create_publisher(Odometry, "/fsdw/estimation/odometry", qos_rel)
        self._pub_path = self.create_publisher(NavPath, "/fsdw/planning/path", qos_rel)
        self._pub_perc_cones = self.create_publisher(ConeArray, "/fsdw/perception/cones", qos_rel)

    def _stamp_key(self, hdr: Header) -> tuple[int, int]:
        return (int(hdr.stamp.sec), int(hdr.stamp.nanosec))

    def _try_step_stamp(self, key: tuple[int, int]) -> None:
        if key in self._processed_stamps:
            return
        if key not in self._perc_by_stamp or key not in self._wheels_by_stamp or key not in self._imu_by_stamp:
            return
        self._processed_stamps.add(key)
        ws = self._wheels_by_stamp.pop(key)
        imu = self._imu_by_stamp.pop(key)
        cones = self._perc_by_stamp.pop(key)
        if ws.valid:
            avg_omega = 0.25 * (ws.fl + ws.fr + ws.rl + ws.rr)
            self._speed = max(0.0, avg_omega * self._wheel_r)
        self._yaw_rate = float(imu.angular_velocity.z)
        self._process_step(cones)

    def _on_wheels(self, msg: WheelSpeeds) -> None:
        key = self._stamp_key(msg.header)
        self._wheels_by_stamp[key] = msg
        self._try_step_stamp(key)

    def _on_imu(self, msg: Imu) -> None:
        key = self._stamp_key(msg.header)
        self._imu_by_stamp[key] = msg
        self._try_step_stamp(key)

    def _update_odometry(self, stamp_s: float) -> None:
        if self._last_time is not None:
            dt = max(0.0, min(0.2, stamp_s - self._last_time))
            ds = self._speed * dt
            self._odom_yaw += self._yaw_rate * dt
            self._odom_x += ds * math.cos(self._odom_yaw)
            self._odom_y += ds * math.sin(self._odom_yaw)
            self._dist_since_gate += ds
        self._last_time = stamp_s

    def _update_lap_counter(self, orange_large: list[tuple[float, float]]) -> None:
        # Wait 2.5 m after final gate sighting so rear-axle base_link cleanly crosses x = 0 into the stop zone
        if self._laps_completed >= self._target_laps and self._dist_since_gate >= 2.5:
            self._braking_to_finish = True
            return

        # Re-arm gate detector after travelling > 40 m past previous crossing
        if not self._gate_armed and self._dist_since_gate > 40.0:
            self._gate_armed = True

        if not self._gate_armed or not orange_large:
            return

        # Gate detected right at the nose (0.3 m <= x <= 3.0 m)
        near_gate = [p for p in orange_large if 0.3 <= p[0] <= 3.0 and abs(p[1]) <= 3.5]
        if near_gate:
            if not self._gate_started:
                self._gate_started = True
            else:
                self._laps_completed += 1
                self.get_logger().info(
                    f"Self-counted lap {self._laps_completed}/{self._target_laps} complete"
                )
            self._gate_armed = False
            self._dist_since_gate = 0.0

    def _cluster_lidar_cones(self, msg: PointCloud2) -> ConeArray:
        """Ground-remove, Euclidean-cluster, and classify raw LiDAR returns into base_link cones."""
        above_ground: list[tuple[float, float, float, float]] = []
        lx_off, ly_off, lz_off = self._lidar_x, self._lidar_y, self._lidar_z
        buf = bytes(msg.data)
        for x, y, z, intensity, _t, _ring in struct.iter_unpack("<fffffH", buf):
            bx = x + lx_off
            by = y + ly_off
            bz = z + lz_off
            if bx < 0.3 or bx > 18.0 or abs(by) > 12.0:
                continue
            if bz < 0.06 or bz > 0.62:
                continue
            above_ground.append((bx, by, bz, intensity))

        # Simple Euclidean clustering in XY (radius 0.45 m)
        n = len(above_ground)
        visited = [False] * n
        clusters: list[list[tuple[float, float, float, float]]] = []
        r2_thresh = 0.45 * 0.45

        for i in range(n):
            if visited[i]:
                continue
            visited[i] = True
            queue = [i]
            cluster = [above_ground[i]]
            head = 0
            while head < len(queue):
                cur = above_ground[queue[head]]
                head += 1
                cx, cy = cur[0], cur[1]
                for j in range(n):
                    if visited[j]:
                        continue
                    dx = above_ground[j][0] - cx
                    dy = above_ground[j][1] - cy
                    if dx * dx + dy * dy <= r2_thresh:
                        visited[j] = True
                        queue.append(j)
                        cluster.append(above_ground[j])
            if len(cluster) >= 2:
                clusters.append(cluster)

        out = ConeArray()
        out.header = Header(stamp=msg.header.stamp, frame_id="base_link")
        for cl in clusters:
            k = len(cl)
            mx = sum(p[0] for p in cl) / k
            my = sum(p[1] for p in cl) / k
            max_z = max(p[2] for p in cl)

            # Classify purely from physical LiDAR height and reflectivity profile
            if max_z > 0.37:
                color = Cone.COLOR_ORANGE_LARGE
            else:
                body_ints = [p[3] for p in cl if p[3] < 155.0]
                if body_ints:
                    mean_body = sum(body_ints) / len(body_ints)
                    color = Cone.COLOR_YELLOW if mean_body > 88.0 else Cone.COLOR_BLUE
                else:
                    mean_all = sum(p[3] for p in cl) / k
                    color = Cone.COLOR_YELLOW if mean_all < 203.0 else Cone.COLOR_BLUE

            cm = Cone()
            cm.id = -1
            cm.color = color
            cm.color_confidence = 0.85
            cm.detection_confidence = min(1.0, k / 6.0)
            cm.position = Point(x=mx, y=my, z=0.0)
            out.cones.append(cm)

        self._pub_perc_cones.publish(out)
        return out

    def _on_lidar(self, msg: PointCloud2) -> None:
        cones_msg = self._cluster_lidar_cones(msg)
        key = self._stamp_key(cones_msg.header)
        self._perc_by_stamp[key] = cones_msg
        self._try_step_stamp(key)

    def _on_cones(self, msg: ConeArray) -> None:
        key = self._stamp_key(msg.header)
        self._perc_by_stamp[key] = msg
        self._try_step_stamp(key)

    def _plan_midpoints(
        self,
        blues: list[tuple[float, float]],
        yellows: list[tuple[float, float]],
    ) -> list[tuple[float, float]]:
        midpoints: list[tuple[float, float]] = []
        used_y: set[int] = set()

        for bx, by in blues:
            best_j = -1
            best_d = 6.0
            for j, (yx, yy) in enumerate(yellows):
                d = math.hypot(bx - yx, by - yy)
                if 1.5 <= d <= best_d:
                    best_d = d
                    best_j = j
            if best_j >= 0:
                yx, yy = yellows[best_j]
                used_y.add(best_j)
                midpoints.append((0.5 * (bx + yx), 0.5 * (by + yy)))
            else:
                midpoints.append((bx, by - self._half_w))

        for j, (yx, yy) in enumerate(yellows):
            if j not in used_y:
                midpoints.append((yx, yy + self._half_w))

        midpoints.sort(key=lambda p: math.hypot(p[0], p[1]))
        return midpoints

    def _process_step(self, msg: ConeArray) -> None:
        stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self._update_odometry(stamp_s)

        blues: list[tuple[float, float]] = []
        yellows: list[tuple[float, float]] = []
        orange_large: list[tuple[float, float]] = []

        for c in msg.cones:
            x, y = float(c.position.x), float(c.position.y)
            if x < 0.3 or math.hypot(x, y) > 18.0:
                continue
            if c.color == Cone.COLOR_BLUE:
                blues.append((x, y))
            elif c.color == Cone.COLOR_YELLOW:
                yellows.append((x, y))
            elif c.color == Cone.COLOR_ORANGE_LARGE:
                orange_large.append((x, y))
                if y >= 0.0:
                    blues.append((x, y))
                else:
                    yellows.append((x, y))

        self._update_lap_counter(orange_large)
        midpoints = self._plan_midpoints(blues, yellows)

        # Publish estimated odometry
        odom = Odometry()
        odom.header = Header(stamp=msg.header.stamp, frame_id="odom")
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = self._odom_x
        odom.pose.pose.position.y = self._odom_y
        odom.pose.pose.orientation = _yaw_to_quat(self._odom_yaw)
        odom.twist.twist.linear.x = self._speed
        odom.twist.twist.angular.z = self._yaw_rate
        self._pub_odom.publish(odom)

        # Publish planned local path
        path_msg = NavPath()
        path_msg.header = Header(stamp=msg.header.stamp, frame_id="base_link")
        for mx, my in midpoints:
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = mx
            ps.pose.position.y = my
            path_msg.poses.append(ps)
        self._pub_path.publish(path_msg)

        # Pure pursuit steering + curvature-limited speed control
        lookahead = 2.8 + 0.25 * self._speed
        target = None
        for mx, my in midpoints:
            if math.hypot(mx, my) >= lookahead:
                target = (mx, my)
                break
        if target is None and midpoints:
            target = midpoints[-1]

        if target is not None:
            tx, ty = target
            ld2 = max(0.5, tx * tx + ty * ty)
            kappa = 2.0 * ty / ld2
            steer = math.atan(self._wheelbase * kappa)
            steer = max(-0.45, min(0.45, steer))
            self._last_steer = steer
            abs_kappa = abs(kappa)
        else:
            steer = 0.8 * self._last_steer
            abs_kappa = 0.05

        if self._braking_to_finish:
            v_ref = 0.0
            accel = -10.0 if self._speed > 0.05 else 0.0
        else:
            v_curve = math.sqrt(self._max_lat_accel / max(abs_kappa, 1e-3))
            v_ref = min(self._target_speed, v_curve)
            accel = max(-10.0, min(8.0, 2.2 * (v_ref - self._speed)))

        # Publish ControlCommand stamped with incoming sensor timestamp (step-synced barrier)
        cmd = ControlCommand()
        cmd.header = Header(stamp=msg.header.stamp, frame_id="base_link")
        cmd.steering_angle = float(steer)
        cmd.longitudinal_mode = ControlCommand.LONGITUDINAL_ACCELERATION
        cmd.acceleration = float(accel)
        self._pub_cmd.publish(cmd)

        # Publish AsStatus with self-counted lap counter
        st = AsStatus()
        st.header = Header(stamp=msg.header.stamp, frame_id="base_link")
        st.ready = True
        st.finished = bool(self._braking_to_finish and self._speed < 0.08)
        st.emergency_request = False
        st.lap_counter = int(self._laps_completed)
        self._pub_status.publish(st)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = ReferenceStackNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
