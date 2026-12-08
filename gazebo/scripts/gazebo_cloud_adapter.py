#!/usr/bin/env python3
"""Adapt Gazebo PointCloud2 scans to Lightning-LM's M20 input contract."""

import math
from collections import deque
from dataclasses import dataclass
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from rclpy.time import Time
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformException, TransformListener


def xyz(vector):
    return np.array([vector.x, vector.y, vector.z])


def rotation(x, y, z, w):
    x, y, z, w = np.asarray([x, y, z, w]) / np.linalg.norm([x, y, z, w])
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])


def origin_of(element):
    attrs = {} if element is None else element.attrib
    pos = np.array([float(s) for s in attrs.get("xyz", "0 0 0").split()])
    roll, pitch, yaw = (float(s) / 2 for s in attrs.get("rpy", "0 0 0").split())
    cr, cp, cy = map(math.cos, (roll, pitch, yaw))
    sr, sp, sy = map(math.sin, (roll, pitch, yaw))
    return pos, rotation(sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy,
                         cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy)


@dataclass
class Collision:
    kind: str
    size: np.ndarray
    origin: np.ndarray
    axes: np.ndarray

    def contains(self, link_points, padding):
        p = (link_points - self.origin) @ self.axes
        if self.kind == "box":
            return (np.abs(p) <= self.size / 2 + padding).all(axis=1)
        if self.kind == "cylinder":
            radius, length = self.size
            return ((p[:, 0]**2 + p[:, 1]**2 <= (radius + padding)**2)
                    & (np.abs(p[:, 2]) <= length / 2 + padding))
        return (p*p).sum(axis=1) <= (self.size[0] + padding)**2


def read_collisions(urdf):
    links = {}
    for link in ET.fromstring(urdf).findall("link"):
        shapes = []
        for collision in link.findall("collision"):
            origin, axes = origin_of(collision.find("origin"))
            geometry = collision.find("geometry")
            if geometry is None or len(geometry) != 1:
                raise ValueError(f"invalid collision geometry on {link.attrib['name']}")
            shape = geometry[0]
            if shape.tag == "box":
                size = list(map(float, shape.attrib["size"].split()))
            elif shape.tag == "cylinder":
                size = [float(shape.attrib[k]) for k in ("radius", "length")]
            elif shape.tag == "sphere":
                size = [float(shape.attrib["radius"])]
            else:
                raise ValueError(f"unsupported {shape.tag} collision on {link.attrib['name']}")
            if not all(math.isfinite(v) and v > 0 for v in size):
                raise ValueError("collision dimensions must be positive")
            shapes.append(Collision(shape.tag, np.asarray(size), origin, axes))
        if shapes:
            links[link.attrib["name"]] = shapes
    if not links:
        raise ValueError("robot_description contains no collision geometry")
    return links


def robot_hits(points, collisions, transforms, padding):
    hits = np.zeros(len(points), dtype=bool)
    for link, shapes in collisions.items():
        matrix, translation = transforms[link]
        link_points = points @ matrix.T + translation
        for shape in shapes:
            hits |= shape.contains(link_points, padding)
    return hits


def sensor_qos(depth):
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )


class GazeboCloudAdapter(Node):
    def __init__(self):
        super().__init__("gazebo_cloud_adapter")
        self.declare_parameter("input_topic", "/sim/front_lidar/points")
        self.declare_parameter("output_topic", "/LIDAR/POINTS")
        self.declare_parameter("filtered_topic", "/sim/front_lidar/points_filtered")
        self.declare_parameter("self_filter", True)
        self.declare_parameter("self_filter_padding_m", 0.03)
        self.declare_parameter("horizontal_samples", 60)
        self.declare_parameter("scan_rate", 10.0)
        # p_imu = p_lidar + T for the parallel simulated sensor frames.
        self.declare_parameter("lidar_to_imu_translation", [0.25708, 0.0268, -0.0565])

        self.horizontal_samples = self.get_parameter("horizontal_samples").value
        self.scan_rate = self.get_parameter("scan_rate").value
        self.translation = self.get_parameter("lidar_to_imu_translation").value
        self.self_filter = self.get_parameter("self_filter").value
        self.padding = self.get_parameter("self_filter_padding_m").value
        if not math.isfinite(self.padding) or self.padding < 0:
            raise ValueError("self_filter_padding_m must be finite and nonnegative")
        if self.horizontal_samples < 2:
            raise ValueError("horizontal_samples must be at least 2")
        if self.scan_rate <= 0.0:
            raise ValueError("scan_rate must be positive")
        if len(self.translation) != 3:
            raise ValueError("lidar_to_imu_translation must contain three values")

        input_topic = self.get_parameter("input_topic").value
        output_topic = self.get_parameter("output_topic").value
        self.publisher = self.create_publisher(PointCloud2, output_topic, sensor_qos(16))
        filtered_topic = self.get_parameter("filtered_topic").value
        self.filtered_publisher = self.create_publisher(PointCloud2, filtered_topic, sensor_qos(2))
        self.collisions = None
        self.pending_scans = deque(maxlen=8)
        self.dropped_scans = 0
        self.last_warning = -math.inf
        if self.self_filter:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.create_subscription(
                String, "/robot_description", self.load_description,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.create_timer(0.01, self.process_pending)
        self.subscription = self.create_subscription(
            PointCloud2, input_topic, self.adapt, sensor_qos(1)
        )
        self.output_fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
            PointField(name="timestamp", offset=16, datatype=PointField.FLOAT64, count=1),
        ]
        self.filtered_fields = self.output_fields[:4]
        self.seen_scan = False
        self.get_logger().info(
            f"adapting {input_topic} -> {output_topic}, "
            f"{self.horizontal_samples} columns at {self.scan_rate:g} Hz"
        )

    def load_description(self, message):
        try:
            self.collisions = read_collisions(message.data)
        except (ET.ParseError, ValueError, KeyError) as exc:
            self.collisions = None
            self.get_logger().error(f"Cannot build LiDAR self-mask: {exc}")
            return
        count = sum(map(len, self.collisions.values()))
        self.get_logger().info(
            f"LiDAR self-mask ready: {count} collision shapes on {len(self.collisions)} links")

    def warn_drop(self, reason):
        self.dropped_scans += 1
        now = time.monotonic()
        if now - self.last_warning >= 3:
            self.last_warning = now
            self.get_logger().warning(
                f"Dropped {self.dropped_scans} unfilterable scan(s): {reason}")

    def adapt(self, message):
        if not self.self_filter:
            self.publish_scan(message)
            return
        if message.header.frame_id != "front_lidar_link":
            self.warn_drop("expected front_lidar_link")
            return
        if len(self.pending_scans) == self.pending_scans.maxlen:
            self.warn_drop("self-filter queue full")
        self.pending_scans.append((time.monotonic(), message))

    def process_pending(self):
        while self.pending_scans:
            received, message = self.pending_scans[0]
            try:
                if self.collisions is None:
                    raise ValueError("waiting for robot_description")
                stamp = Time.from_msg(message.header.stamp)
                if stamp.nanoseconds == 0:
                    raise ValueError("scan has no acquisition timestamp")
                transforms = {}
                for link in self.collisions:
                    t = self.tf_buffer.lookup_transform(link, message.header.frame_id, stamp).transform
                    q = t.rotation
                    transforms[link] = rotation(q.x, q.y, q.z, q.w), xyz(t.translation)
            except (TransformException, ValueError) as exc:
                if time.monotonic() - received < 0.35:
                    return
                self.pending_scans.popleft()
                self.warn_drop(str(exc))
                continue
            self.pending_scans.popleft()
            self.publish_scan(message, transforms)

    def publish_scan(self, message, transforms=None):
        available = {field.name for field in message.fields}
        required = {"x", "y", "z", "intensity"}
        if not required.issubset(available):
            self.get_logger().error(
                f"input cloud fields {sorted(available)} do not contain {sorted(required)}"
            )
            return

        scan_end_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        scan_period_ns = round(1_000_000_000 / self.scan_rate)
        scan_start_ns = max(0, scan_end_ns - scan_period_ns)
        scan_start = scan_start_ns * 1e-9
        scan_period = scan_period_ns * 1e-9
        column_denominator = self.horizontal_samples - 1
        tx, ty, tz = self.translation

        output_points = []
        sensor_points = []
        rejected_body = 0
        input_points = point_cloud2.read_points(
            message, field_names=("x", "y", "z", "intensity"), skip_nans=False
        )
        if transforms is not None:
            points = np.column_stack([input_points[k] for k in ("x", "y", "z")])
            # Filter at the original scan timestamp before either adaptation.
            # NaNs never count as robot hits and are skipped by the loop below.
            finite = np.isfinite(points).all(axis=1)
            hit_mask = np.zeros(len(points), dtype=bool)
            hit_mask[finite] = robot_hits(points[finite], self.collisions,
                                          transforms, self.padding)
        else:
            hit_mask = None
        for index, point in enumerate(input_points):
            x, y, z, intensity = (float(value) for value in point)
            if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
                continue
            if hit_mask is not None and hit_mask[index]:
                rejected_body += 1
                continue
            if not math.isfinite(intensity):
                intensity = 0.0
            column = index % self.horizontal_samples
            timestamp = scan_start + scan_period * column / column_denominator
            output_points.append((x + tx, y + ty, z + tz, intensity, timestamp))
            sensor_points.append((x, y, z, intensity))

        header = Header()
        header.frame_id = "imu_link"
        header.stamp.sec = scan_start_ns // 1_000_000_000
        header.stamp.nanosec = scan_start_ns % 1_000_000_000
        output = point_cloud2.create_cloud(header, self.output_fields, output_points)
        if output_points:
            self.publisher.publish(output)
            if self.filtered_publisher.get_subscription_count():
                self.filtered_publisher.publish(point_cloud2.create_cloud(
                    message.header, self.filtered_fields, sensor_points))

        if not self.seen_scan:
            self.seen_scan = True
            self.get_logger().info(
                f"first scan: kept={len(output_points)}, rejected_self={rejected_body}, "
                f"self_filter={self.self_filter}"
            )


def main(args=None):
    rclpy.init(args=args)
    node = GazeboCloudAdapter()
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
