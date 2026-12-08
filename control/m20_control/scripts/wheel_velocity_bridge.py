#!/usr/bin/env python3
"""Simulation-only bounded wheel-speed controller for the Gazebo M20."""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class WheelVelocityBridge(Node):
    JOINTS = (
        "fl_wheel_joint",
        "fr_wheel_joint",
        "hl_wheel_joint",
        "hr_wheel_joint",
    )

    def __init__(self):
        super().__init__("m20_wheel_velocity_bridge")
        self.declare_parameter("kp", 0.15)
        self.declare_parameter("effort_limit", 4.0)
        self.declare_parameter("command_timeout", 0.5)
        self._kp = float(self.get_parameter("kp").value)
        self._limit = float(self.get_parameter("effort_limit").value)
        self._timeout = float(self.get_parameter("command_timeout").value)
        self._target = [0.0] * 4
        self._velocity = None
        self._last_command_ns = self.get_clock().now().nanoseconds
        self._effort = self.create_publisher(
            Float64MultiArray, "/wheel_effort_controller/commands", 10
        )
        self.create_subscription(
            Float64MultiArray,
            "/wheel_velocity_controller/commands",
            self._command_callback,
            10,
        )
        self.create_subscription(JointState, "/joint_states", self._state_callback, 10)
        self.create_timer(0.005, self._update)

    def _command_callback(self, message):
        if len(message.data) != 4 or not all(math.isfinite(value) for value in message.data):
            self.get_logger().error("wheel velocity command must contain four finite values")
            return
        self._target = list(message.data)
        self._last_command_ns = self.get_clock().now().nanoseconds

    def _state_callback(self, message):
        velocities = dict(zip(message.name, message.velocity))
        if all(name in velocities for name in self.JOINTS):
            self._velocity = [velocities[name] for name in self.JOINTS]

    def _update(self):
        if self._velocity is None or self._effort.get_subscription_count() == 0:
            return
        age = (self.get_clock().now().nanoseconds - self._last_command_ns) * 1e-9
        target = self._target if age <= self._timeout else [0.0] * 4
        efforts = [
            max(-self._limit, min(self._limit, self._kp * (wanted - measured)))
            for wanted, measured in zip(target, self._velocity)
        ]
        self._effort.publish(Float64MultiArray(data=efforts))


def main(args=None):
    rclpy.init(args=args)
    node = WheelVelocityBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
