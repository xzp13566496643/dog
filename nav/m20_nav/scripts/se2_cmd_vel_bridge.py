#!/usr/bin/env python3
"""Fail-closed adapter from the SE(2) local planner to the M20 RL command topic."""

import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


def command_qos():
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )


class Se2CmdVelBridge(Node):
    def __init__(self):
        super().__init__("se2_cmd_vel_bridge")
        defaults = {
            "input_topic": "/se2_scan/cmd_vel_stamped",
            "output_topic": "/rl_deploy/cmd_vel",
            "accepted_frames": ["base_link_dog", "base_link"],
            "publish_rate_hz": 10.0,
            "command_timeout_s": 0.20,
            "max_forward_velocity": 0.70,
            "max_side_velocity": 0.50,
            "max_yaw_velocity": 0.70,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.accepted_frames = set(self.get_parameter("accepted_frames").value)
        self.timeout = float(self.get_parameter("command_timeout_s").value)
        self.limits = (
            float(self.get_parameter("max_forward_velocity").value),
            float(self.get_parameter("max_side_velocity").value),
            float(self.get_parameter("max_yaw_velocity").value),
        )
        rate = float(self.get_parameter("publish_rate_hz").value)
        if rate <= 0.0 or self.timeout <= 0.0 or any(limit <= 0.0 for limit in self.limits):
            raise ValueError("rates, timeout and limits must be positive")
        self.publisher = self.create_publisher(
            Twist, str(self.get_parameter("output_topic").value), command_qos())
        self.subscription = self.create_subscription(
            TwistStamped,
            str(self.get_parameter("input_topic").value),
            self.receive,
            command_qos(),
        )
        self.lock = threading.Lock()
        self.command = Twist()
        self.received_at = -math.inf
        self.rejected = 0
        self.create_timer(1.0 / rate, self.publish)
        self.get_logger().warning(
            "SE(2) command output is enabled; stop the keyboard teleop to avoid two cmd_vel publishers")

    def receive(self, message):
        values = (message.twist.linear.x, message.twist.linear.y, message.twist.angular.z)
        invalid_unused = (
            message.twist.linear.z != 0.0 or message.twist.angular.x != 0.0 or
            message.twist.angular.y != 0.0)
        if message.header.frame_id not in self.accepted_frames or invalid_unused or not all(
                math.isfinite(value) for value in values):
            self.rejected += 1
            return
        command = Twist()
        command.linear.x = max(-self.limits[0], min(self.limits[0], values[0]))
        command.linear.y = max(-self.limits[1], min(self.limits[1], values[1]))
        command.angular.z = max(-self.limits[2], min(self.limits[2], values[2]))
        with self.lock:
            self.command = command
            self.received_at = time.monotonic()

    def publish(self):
        with self.lock:
            fresh = time.monotonic() - self.received_at <= self.timeout
            command = self.command if fresh else Twist()
        self.publisher.publish(command)

    def stop(self):
        for _ in range(3):
            self.publisher.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = Se2CmdVelBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
