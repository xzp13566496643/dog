#!/usr/bin/env python3
"""Connect flat ASA paths and Gazebo sensors to the Humble Nav2 controller."""

import json
import math
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry, Path
from nav2_msgs.action import FollowPath
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String


MPPI_PATH_SPACING_M = 0.05


def route_data(doc, frame):
    if doc.get("schema") != 1 or doc.get("frame_id") != frame:
        raise ValueError("invalid ASA route frame or schema")
    stamp = doc["stamp"]
    if (not isinstance(stamp, list) or len(stamp) != 2 or
            any(type(value) is not int for value in stamp) or
            stamp[0] < 0 or not 0 <= stamp[1] < 10**9):
        raise ValueError("invalid ASA route timestamp")
    rows, modes = doc["poses"], doc["modes"]
    if not isinstance(rows, list) or not isinstance(modes, list):
        raise ValueError("invalid ASA pose or mode list")
    if not rows and not modes:
        return tuple(stamp), None
    a = np.asarray(rows, dtype=np.float64)
    if a.ndim != 2 or a.shape[0] < 2 or a.shape[1] != 4 or not np.isfinite(a).all():
        raise ValueError("invalid ASA path geometry")
    if (not modes or any(mode.get("terrain") != "flat" for mode in modes)
            or np.ptp(a[:, 2]) > .25):
        raise ValueError("MPPI supports flat Gazebo routes only")
    return tuple(stamp), a


def resample_path(poses, max_spacing=MPPI_PATH_SPACING_M):
    """Split long segments without shortcutting the route or losing turn poses."""
    result = [poses[0]]
    for start, end in zip(poses, poses[1:]):
        segments = max(1, math.ceil(np.linalg.norm(end[:3] - start[:3]) / max_spacing))
        delta_yaw = math.remainder(float(end[3] - start[3]), math.tau)
        for step in range(1, segments):
            t = step / segments
            result.append(np.r_[start[:3] + t * (end[:3] - start[:3]),
                                start[3] + t * delta_yaw])
        result.append(end)
    return np.asarray(result)


def obstacle_points(points, lidar_z_in_body):
    z = points[:, 2] + lidar_z_in_body
    return points[np.isfinite(points).all(axis=1) & (z > -.44) & (z < .50)]


class MppiAdapter(Node):
    def __init__(self):
        super().__init__("se2_mppi_adapter")
        self.frame = self.declare_parameter("map_frame", "map").value
        self.lidar_z = self.declare_parameter("lidar_z_in_body_m", -.013).value
        self.route_stamp = None
        self.generation = 0
        self.wanted = None
        self.goal_handle = None
        self.handle_generation = None
        self.sending = False
        self.cancelling = False
        self.reason = "no_path"
        self.odom_at = self.scan_at = self.command_at = -math.inf
        self.previous_odom = None
        self.command = Twist()
        self.last_status = None

        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/se2_global/navigation_route", self.receive_route, retained)
        self.create_subscription(Odometry, "/nvblox_lio/odom", self.receive_odom,
                                 qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "/sim/front_lidar/points_filtered",
                                 self.receive_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, "/m20_nav/mppi_raw_cmd_vel", self.receive_command,
                                 qos_profile_sensor_data)
        # Humble's Nav2 odometry subscriber uses default reliable QoS. The
        # Lightning bridge has a best-effort sensor publisher.
        self.odom = self.create_publisher(Odometry, "/m20_nav/mppi_odom", 10)
        self.obstacles = self.create_publisher(PointCloud2, "/m20_nav/mppi_obstacles",
                                               qos_profile_sensor_data)
        self.output = self.create_publisher(TwistStamped, "/se2_scan/cmd_vel_stamped",
                                            qos_profile_sensor_data)
        self.status = self.create_publisher(String, "/m20_nav/local_status", retained)
        self.follow = ActionClient(self, FollowPath, "/follow_path")
        # A paused Gazebo clock must not keep a previously sent command alive.
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.05, self.tick, clock=self.wall_clock)

    def invalidate(self, reason):
        self.generation += 1
        self.wanted = None
        self.reason = reason
        self.command_at = -math.inf
        self.cancel_active()

    def receive_route(self, msg):
        try:
            stamp, poses = route_data(json.loads(msg.data), self.frame)
        except (ValueError, TypeError, KeyError, AttributeError) as error:
            self.get_logger().warning(f"MPPI route rejected: {error}")
            self.invalidate("mppi_invalid_path")
            return
        if self.route_stamp is not None and stamp <= self.route_stamp:
            return
        self.route_stamp = stamp
        self.invalidate("no_path")
        if poses is not None:
            self.wanted = resample_path(poses)
            self.reason = "mppi_waiting_inputs"

    def receive_odom(self, msg):
        if msg.header.frame_id != self.frame or msg.child_frame_id != "base_link_dog":
            return
        p = msg.pose.pose.position
        t = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        xy = np.array([p.x, p.y])
        if t <= 0 or not np.isfinite([p.x, p.y, p.z]).all():
            return
        if self.previous_odom is not None:
            old_t, old_xy = self.previous_odom
            if t < old_t or np.linalg.norm(xy - old_xy) > .45:
                self.invalidate("mppi_pose_reset")
            elif t == old_t:
                return
        self.previous_odom = (t, xy)
        self.odom_at = time.monotonic()
        self.odom.publish(msg)

    def receive_scan(self, msg):
        if msg.header.frame_id != "front_lidar_link":
            return
        try:
            xyz = point_cloud2.read_points(msg, field_names=("x", "y", "z"))
            xyz = np.column_stack([xyz[name].reshape(-1) for name in ("x", "y", "z")])
        except (ValueError, TypeError, AssertionError):
            return
        if np.count_nonzero(np.isfinite(xyz).all(axis=1)) < 30:
            return
        points = obstacle_points(xyz, self.lidar_z)
        # Keep the original sensor frame and timestamp for costmap raycasting.
        self.obstacles.publish(point_cloud2.create_cloud_xyz32(msg.header, points))
        self.scan_at = time.monotonic()

    def send_goal(self):
        path = Path()
        path.header.frame_id = self.frame
        # ASA uses wall time for query diagnostics. Nav2's TF uses sim time.
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y, z, yaw in self.wanted:
            p = PoseStamped()
            p.header = path.header
            p.pose.position.x, p.pose.position.y, p.pose.position.z = map(float, (x, y, z))
            p.pose.orientation.z = math.sin(yaw / 2)
            p.pose.orientation.w = math.cos(yaw / 2)
            path.poses.append(p)
        msg = FollowPath.Goal(path=path, controller_id="FollowPath", goal_checker_id="goal_checker")
        generation = self.generation
        self.sending = True
        future = self.follow.send_goal_async(msg)
        future.add_done_callback(lambda result: self.goal_response(result, generation))

    def goal_response(self, future, generation):
        self.sending = False
        try:
            handle = future.result()
        except Exception as error:
            self.get_logger().error(f"MPPI action request failed: {error}")
            handle = None
        if handle is None or not handle.accepted:
            if generation == self.generation:
                self.invalidate("mppi_goal_rejected")
            return
        self.goal_handle = handle
        self.handle_generation = generation
        self.command_at = -math.inf
        handle.get_result_async().add_done_callback(lambda result: self.goal_result(result, generation))
        if generation != self.generation:
            self.cancel_active()

    def cancel_active(self):
        if self.goal_handle is not None and not self.cancelling:
            self.cancelling = True
            self.goal_handle.cancel_goal_async()

    def goal_result(self, future, generation):
        self.goal_handle = None
        self.handle_generation = None
        self.cancelling = False
        self.command_at = -math.inf
        if generation != self.generation:
            return
        try:
            success = future.result().status == GoalStatus.STATUS_SUCCEEDED
        except Exception:
            success = False
        self.invalidate("arrived" if success else "mppi_aborted")

    def receive_command(self, msg):
        v = (msg.linear.x, msg.linear.y, msg.angular.z)
        if (self.goal_handle is not None and self.handle_generation == self.generation
                and all(map(math.isfinite, v)) and msg.linear.z == 0.
                and msg.angular.x == 0. and msg.angular.y == 0.):
            self.command, self.command_at = msg, time.monotonic()

    def tick(self):
        now = time.monotonic()
        state = self.reason
        command = Twist()
        if self.wanted is not None:
            if now - self.odom_at > .50:
                state = "stale_pose"
            elif now - self.scan_at > .50:
                state = "stale_cloud"
            elif self.goal_handle is None:
                if not self.sending and self.follow.server_is_ready():
                    self.send_goal()
                state = "mppi_waiting_action"
            elif self.handle_generation != self.generation:
                state = "mppi_waiting_cancel"
            elif now - self.command_at > .22:
                state = "mppi_waiting_command"
            else:
                state = "tracking"
                command = self.command
        # Never send a command cached before a stale-input interval.
        if state in ("stale_pose", "stale_cloud"):
            self.command_at = -math.inf
        out = TwistStamped()
        out.header.frame_id = "base_link_dog"
        out.header.stamp = self.get_clock().now().to_msg()
        out.twist = command
        self.output.publish(out)
        if state != self.last_status:
            self.last_status = state
            self.status.publish(String(data=json.dumps({"state": state, "backend": "mppi"})))
            self.get_logger().info(f"MPPI: {state}")


def main():
    rclpy.init()
    node = MppiAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.invalidate("mppi_stopping")
            node.tick()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
