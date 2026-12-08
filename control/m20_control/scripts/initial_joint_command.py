#!/usr/bin/env python3
"""Send the initial standing pose and stop the wheels at controller startup."""

import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class InitialJointCommand(Node):
    def __init__(self):
        super().__init__("m20_initial_joint_command")
        self.legs = self.create_publisher(
            JointTrajectory, "/leg_trajectory_controller/joint_trajectory", 1
        )
        self.wheels = self.create_publisher(
            Float64MultiArray, "/wheel_velocity_controller/commands", 1
        )

    def send_when_ready(self):
        deadline = time.monotonic() + 30.0
        wheel_command = Float64MultiArray(data=[0.0] * 4)
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            # The wheel controller is spawned first.  Brake it immediately,
            # without waiting for the larger leg controller to finish loading.
            if self.wheels.get_subscription_count():
                self.wheels.publish(wheel_command)
            if self.legs.get_subscription_count() and self.wheels.get_subscription_count():
                leg_command = JointTrajectory()
                leg_command.joint_names = [
                    "fl_hipx_joint", "fl_hipy_joint", "fl_knee_joint",
                    "fr_hipx_joint", "fr_hipy_joint", "fr_knee_joint",
                    "hl_hipx_joint", "hl_hipy_joint", "hl_knee_joint",
                    "hr_hipx_joint", "hr_hipy_joint", "hr_knee_joint",
                ]
                point = JointTrajectoryPoint(
                    positions=[
                        -0.15, -0.8, 1.6,
                        0.15, -0.8, 1.6,
                        -0.15, 0.8, -1.6,
                        0.15, 0.8, -1.6,
                    ],
                    velocities=[0.0] * 12,
                )
                point.time_from_start.sec = 1
                leg_command.points = [point]
                for _ in range(10):
                    self.legs.publish(leg_command)
                    self.wheels.publish(wheel_command)
                    rclpy.spin_once(self, timeout_sec=0.05)
                self.get_logger().info("sent initial leg and wheel commands")
                return True
        self.get_logger().error("controllers did not subscribe within 30 seconds")
        return False


def main(args=None):
    rclpy.init(args=args)
    node = InitialJointCommand()
    try:
        success = node.send_when_ready()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(0 if success else 1)


if __name__ == "__main__":
    main()
