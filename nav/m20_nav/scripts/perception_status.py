#!/usr/bin/env python3
"""Expose the current localization and SCAN obstacle-avoidance states."""

import time

import rclpy
from lightning.srv import GetPose
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from scan_planner_msgs.srv import GetPerceptionStatus
from std_msgs.msg import UInt8


class PerceptionStatus(Node):
    def __init__(self):
        super().__init__("m20_perception_status")
        self.pose_client = self.create_client(GetPose, "/lightning/get_pose")
        self.pose_request = None
        self.pose_requested_at = 0.0
        self.location = 1
        self.location_at = -float("inf")
        self.obstacle_state = 0
        self.obstacle_at = -float("inf")
        self.create_subscription(UInt8, "/m20_scan/planning/obstacle_state",
                                 self.receive_obstacle_state, 1)
        self.create_timer(0.2, self.poll_pose)
        self.create_service(GetPerceptionStatus, "/m20_nav/get_perception_status",
                            self.get_status)

    def poll_pose(self):
        now = time.monotonic()
        if self.pose_request is not None:
            if self.pose_request.done():
                result = self.pose_request.result() if not self.pose_request.cancelled() else None
                if result is not None and now - self.pose_requested_at <= 0.5:
                    self.location = result.location
                    self.location_at = self.pose_requested_at
            elif now - self.pose_requested_at <= 0.5:
                return
            else:
                self.pose_client.remove_pending_request(self.pose_request)
                self.pose_request.cancel()
            self.pose_request = None

        if self.pose_client.service_is_ready():
            self.pose_request = self.pose_client.call_async(GetPose.Request())
            self.pose_requested_at = now

    def receive_obstacle_state(self, msg):
        self.obstacle_state = msg.data
        self.obstacle_at = time.monotonic()

    def get_status(self, _request, response):
        now = time.monotonic()
        response.location = self.location if now - self.location_at <= 0.5 else 1
        response.obs_state = int(now - self.obstacle_at <= 0.5
                                 and self.obstacle_state in (1, 2))
        return response


def main():
    rclpy.init()
    node = PerceptionStatus()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except rclpy_implementation.RCLError:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
