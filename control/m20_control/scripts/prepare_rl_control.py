#!/usr/bin/env python3
"""Stand the simulated M20 and enter zero-velocity RL control before SLAM starts."""

import time

import rclpy
from drdds.msg import RobotStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def command_qos():
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


class PrepareRlControl(Node):
    def __init__(self):
        super().__init__("m20_prepare_rl_control")
        self.declare_parameter("timeout_s", 60.0)
        self.declare_parameter("stable_s", 1.0)
        self.timeout = float(self.get_parameter("timeout_s").value)
        self.stable_time = float(self.get_parameter("stable_s").value)
        if self.timeout <= 0.0 or self.stable_time < 0.0:
            raise ValueError("timeout_s must be positive and stable_s nonnegative")

        self.publisher = self.create_publisher(
            String, "/rl_deploy/command_state", command_qos())
        self.subscription = self.create_subscription(
            RobotStatus, "/rl_deploy/status", self.receive_status, 10)
        self.status = None
        self.phase = "stand"
        self.ready_since = None
        self.last_log = 0.0

    def receive_status(self, message):
        self.status = message

    def request(self, state):
        self.publisher.publish(String(data=state))

    def step(self):
        now = time.monotonic()
        if self.phase == "stand":
            self.request("stand")
            if self.status is not None and self.status.current_state == "stand":
                self.phase = "rl_control"
                self.get_logger().info(
                    "stand controller accepted; waiting for the official stand trajectory")
        elif self.phase == "rl_control":
            # The official FSM retains this request and changes state only after
            # its two-stage stand trajectory has completed in simulation time.
            self.request("rl_control")
            if (self.status is not None and
                    self.status.current_state == "rl_control" and
                    self.status.telemetry_fresh):
                if self.ready_since is None:
                    self.ready_since = now
                    self.get_logger().info("RL control reached; checking stable telemetry")
                elif now - self.ready_since >= self.stable_time:
                    return True
            else:
                self.ready_since = None

        if now - self.last_log >= 5.0:
            current = self.status.current_state if self.status is not None else "no status"
            telemetry = self.status.telemetry_fresh if self.status is not None else False
            self.get_logger().info(
                f"preparing control: request={self.phase}, current={current}, "
                f"telemetry_fresh={telemetry}")
            self.last_log = now
        return False


def main(args=None):
    rclpy.init(args=args)
    node = PrepareRlControl()
    deadline = time.monotonic() + node.timeout
    success = False
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.step():
                success = True
                node.get_logger().info(
                    "M20 is standing in RL control; localization may now start")
                break
        if not success:
            node.get_logger().error("M20 did not reach stable RL control before timeout")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(0 if success else 1)


if __name__ == "__main__":
    main()
