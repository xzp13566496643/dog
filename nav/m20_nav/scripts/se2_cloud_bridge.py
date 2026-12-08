#!/usr/bin/env python3
"""Adapt the instantaneous Gazebo scan to the SE(2) navigation cloud contract."""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header


def sensor_qos(depth):
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )


def translate_point(point, translation):
    values = tuple(float(value) for value in point)
    if len(values) != 4:
        raise ValueError("expected x, y, z and intensity")
    x, y, z, intensity = values
    if not all(math.isfinite(value) for value in (x, y, z)):
        return None
    if not math.isfinite(intensity):
        intensity = 0.0
    return (
        x + translation[0],
        y + translation[1],
        z + translation[2],
        intensity,
    )


class Se2CloudBridge(Node):
    def __init__(self):
        super().__init__("se2_cloud_bridge")
        self.declare_parameter("input_topic", "/sim/front_lidar/points")
        self.declare_parameter("raw_output_topic", "/LIDAR/POINTS_NX")
        self.declare_parameter("body_output_topic", "/nvblox_lio/body_cloud")
        self.declare_parameter("output_frame", "base_link_dog")
        # front_lidar_link is parallel to base_link in the simulation URDF.
        self.declare_parameter("lidar_to_body_translation", [0.32028, 0.0, -0.013])

        self.translation = tuple(
            float(value) for value in self.get_parameter("lidar_to_body_translation").value)
        if len(self.translation) != 3 or not all(
                math.isfinite(value) for value in self.translation):
            raise ValueError("lidar_to_body_translation must contain three finite values")
        self.output_frame = str(self.get_parameter("output_frame").value)
        if not self.output_frame:
            raise ValueError("output_frame must not be empty")

        self.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        self.raw_publisher = self.create_publisher(
            PointCloud2, str(self.get_parameter("raw_output_topic").value), sensor_qos(2))
        self.body_publisher = self.create_publisher(
            PointCloud2, str(self.get_parameter("body_output_topic").value), sensor_qos(2))
        self.subscription = self.create_subscription(
            PointCloud2,
            str(self.get_parameter("input_topic").value),
            self.receive,
            sensor_qos(1),
        )
        self.seen_scan = False
        self.get_logger().info(
            f"adapting {self.get_parameter('input_topic').value} to "
            f"{self.get_parameter('raw_output_topic').value} and "
            f"{self.get_parameter('body_output_topic').value} in {self.output_frame}")

    def receive(self, message):
        available = {field.name for field in message.fields}
        required = {"x", "y", "z", "intensity"}
        if not required.issubset(available):
            self.get_logger().error(
                f"input cloud fields {sorted(available)} do not contain {sorted(required)}")
            return

        points = []
        for point in point_cloud2.read_points(
                message, field_names=("x", "y", "z", "intensity"), skip_nans=False):
            translated = translate_point(point, self.translation)
            if translated is not None:
                points.append(translated)

        header = Header(stamp=message.header.stamp, frame_id=self.output_frame)
        output = point_cloud2.create_cloud(header, self.fields, points)
        self.raw_publisher.publish(output)
        self.body_publisher.publish(output)
        if not self.seen_scan:
            self.seen_scan = True
            self.get_logger().info(f"published first SE(2) cloud with {len(points)} finite points")


def main(args=None):
    rclpy.init(args=args)
    node = Se2CloudBridge()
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
