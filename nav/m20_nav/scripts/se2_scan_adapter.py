#!/usr/bin/env python3
"""Translate ASA routes to SCAN and gate the selected controller's RL commands."""

import json
import math
import time

from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Header, String

from se2_mppi_adapter import route_data


def ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def flat_path(segments, frame):
    """Use ASA ground heights, removing XY duplicates from pivot/heading points."""
    path = Path()
    path.header.frame_id = frame
    if not segments:
        return path
    if any(segment.terrain != "flat" for segment in segments):
        raise ValueError("stairs_unsupported")
    poses = [pose for segment in segments for pose in segment.poses]
    for index, (x, y, z, yaw) in enumerate(poses):
        if path.poses:
            previous = path.poses[-1].pose.position
            if math.hypot(x - previous.x, y - previous.y) < 0.035:
                if index != len(poses) - 1 or len(path.poses) == 1:
                    continue
                path.poses.pop()
        item = PoseStamped()
        item.header.frame_id = frame
        item.pose.position.x, item.pose.position.y, item.pose.position.z = float(x), float(y), float(z)
        item.pose.orientation.z, item.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        path.poses.append(item)
    if len(path.poses) < 2:
        raise ValueError("empty_translation")
    return path


class Se2ScanAdapter(Node):
    def __init__(self):
        super().__init__("se2_scan_adapter")
        self.frame = self.declare_parameter("map_frame", "map").value
        self.body_frame = "base_link_dog"
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(Path, "/m20_scan/initial_path", 1)
        self.status_pub = self.create_publisher(String, "/m20_nav/local_status", retained)
        self.out = self.create_publisher(TwistStamped, "/se2_scan/cmd_vel_stamped",
                                         qos_profile_sensor_data)
        self.create_subscription(String, "/se2_global/navigation_route", self.route, retained)
        self.create_subscription(Odometry, "/nvblox_lio/odom", self.odom, qos_profile_sensor_data)
        self.create_subscription(Header, "/m20_scan/grid_map/fused_lidar", self.fused,
                                 qos_profile_sensor_data)
        self.create_subscription(TwistStamped, "/m20_scan/planning/route_cmd_vel",
                                 self.command, 1)
        self.pending = None
        self.active = 0
        self.last_identity = 0
        self.last_odom = None
        self.last_scan = None
        self.last_status = None
        self.active_target = None
        self.create_timer(0.05, self.dispatch, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.status("no_path")

    def status(self, state):
        if state != self.last_status:
            self.last_status = state
            self.status_pub.publish(String(data=json.dumps({"backend": "scan", "state": state})))
            self.get_logger().info(f"SCAN: {state}")

    def stop(self):
        out = TwistStamped()
        out.header.frame_id = self.body_frame
        out.header.stamp = self.get_clock().now().to_msg()
        self.out.publish(out)

    def cancel(self):
        self.active = 0
        self.active_target = None
        self.pending = None
        clear = Path()
        clear.header.frame_id = self.frame
        # Published on the same reliable topic before the replacement route.
        self.path_pub.publish(clear)
        self.stop()

    def route(self, msg):
        self.cancel()
        try:
            _, segments = route_data(json.loads(msg.data), self.frame)
            path = flat_path(segments, self.frame)
        except (KeyError, TypeError, ValueError) as error:
            self.status("stairs_unsupported" if str(error) == "stairs_unsupported"
                        else "invalid_route")
            self.get_logger().warning(f"Rejected ASA route: {error}")
            return
        if path.poses:
            self.pending = path
            self.status("waiting_for_inputs")
        else:
            self.status("no_path")

    def odom(self, msg):
        if msg.header.frame_id == self.frame and msg.child_frame_id == self.body_frame:
            p = msg.pose.pose.position
            self.last_odom = (ns(msg.header.stamp), time.monotonic(), (p.x, p.y))

    def fused(self, msg):
        if msg.frame_id == self.frame:
            self.last_scan = (ns(msg.stamp), time.monotonic())

    def ready(self):
        now = self.get_clock().now().nanoseconds
        wall = time.monotonic()
        return all(value is not None and value[0] > 0
                   # The displayed /clock arrives at 10 Hz and can trail sensor messages.
                   and -300_000_000 <= now - value[0] <= 650_000_000
                   and wall - value[1] <= 1.0 for value in (self.last_odom, self.last_scan))

    def dispatch(self):
        if not self.ready():
            if self.active:
                self.cancel()
                self.status("input_lost_new_goal_required")
            return
        if self.pending is None or self.path_pub.get_subscription_count() == 0:
            return
        now = self.get_clock().now().nanoseconds
        self.active = self.last_identity = max(now, self.last_identity + 1)
        stamp = self.pending.header.stamp
        stamp.sec, stamp.nanosec = divmod(self.active, 10**9)
        target = self.pending.poses[-1].pose.position
        self.active_target = (target.x, target.y)
        for pose in self.pending.poses:
            pose.header.stamp = stamp
        self.path_pub.publish(self.pending)
        self.pending = None
        self.status("planning")

    def command(self, msg):
        if not self.active or ns(msg.header.stamp) != self.active or not self.ready():
            return
        twist = msg.twist
        if not all(math.isfinite(v) for v in (twist.linear.x, twist.linear.y, twist.angular.z)):
            return
        moving = max(abs(twist.linear.x), abs(twist.linear.y), abs(twist.angular.z)) > 1e-4
        if moving:
            self.status("tracking")
        elif self.active_target and math.dist(self.active_target, self.last_odom[2]) <= 0.15:
            self.status("arrived")
        elif self.last_status == "tracking":
            self.status("holding")
        # The controller tags output with the route ID. The bridge exposes an actual
        # simulation clock stamp to the shared (MPPI/SCAN) RL command interface.
        msg.header.frame_id = self.body_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        self.out.publish(msg)


def main():
    rclpy.init()
    node = Se2ScanAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
