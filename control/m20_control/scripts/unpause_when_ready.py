#!/usr/bin/env python3
"""Unpause Gazebo after its ros2_control resource manager is available."""

import time

import rclpy
from controller_manager_msgs.srv import ListControllers
from rclpy.node import Node
from std_srvs.srv import Empty


def main(args=None):
    rclpy.init(args=args)
    node = Node("m20_unpause_when_ready")
    manager = node.create_client(ListControllers, "/controller_manager/list_controllers")
    unpause = node.create_client(Empty, "/unpause_physics")
    success = False
    try:
        if not manager.wait_for_service(timeout_sec=30.0):
            node.get_logger().error("controller manager did not appear within 30 seconds")
            raise SystemExit(1)
        if not unpause.wait_for_service(timeout_sec=10.0):
            node.get_logger().error("Gazebo unpause service did not appear within 10 seconds")
            raise SystemExit(1)
        # Controller activation is processed by Gazebo's update loop, which is
        # stopped while the world is paused.  The service appears only after
        # GazeboSystem has parsed and applied the URDF initial joint states.
        time.sleep(0.5)
        future = unpause.call_async(Empty.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        success = future.done() and future.exception() is None
        if success:
            node.get_logger().info("unpaused Gazebo after ros2_control initialization")
        else:
            node.get_logger().error("failed to unpause Gazebo")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(0 if success else 1)


if __name__ == "__main__":
    main()
