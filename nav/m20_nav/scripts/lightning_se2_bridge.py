#!/usr/bin/env python3
"""Adapt Lightning's high-frequency global pose to the SE(2) navigation contract."""

import json
import math

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster


def normalize_quaternion(values):
    norm = math.sqrt(sum(value * value for value in values))
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError("invalid quaternion")
    result = tuple(value / norm for value in values)
    return tuple(-value for value in result) if result[3] < 0.0 else result


def quaternion_conjugate(q):
    return -q[0], -q[1], -q[2], q[3]


def quaternion_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def rotate_vector(q, vector):
    pure = vector[0], vector[1], vector[2], 0.0
    rotated = quaternion_multiply(quaternion_multiply(q, pure), quaternion_conjugate(q))
    return rotated[:3]


def sensor_position(body_position, body_q, body_to_sensor_translation):
    offset = rotate_vector(body_q, body_to_sensor_translation)
    return tuple(body_position[i] + offset[i] for i in range(3))


def body_twist(previous_position, previous_q, position, q, dt):
    if not math.isfinite(dt) or dt <= 0.0:
        return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
    world_velocity = tuple((position[i] - previous_position[i]) / dt for i in range(3))
    linear = rotate_vector(quaternion_conjugate(q), world_velocity)
    delta = normalize_quaternion(quaternion_multiply(quaternion_conjugate(previous_q), q))
    vector_norm = math.sqrt(delta[0] ** 2 + delta[1] ** 2 + delta[2] ** 2)
    if vector_norm < 1e-12:
        angular = (0.0, 0.0, 0.0)
    else:
        angle = 2.0 * math.atan2(vector_norm, max(0.0, delta[3]))
        angular = tuple(delta[i] * angle / (vector_norm * dt) for i in range(3))
    return linear, angular


def sensor_qos(depth):
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )


class LightningSe2Bridge(Node):
    def __init__(self):
        super().__init__("lightning_se2_bridge")
        defaults = {
            "input_pose_topic": "/lightning/pose",
            "odom_topic": "/nvblox_lio/odom",
            "lidar_odom_topic": "/nvblox_lio/odom_lidar",
            "lidar_pose_topic": "/nvblox_lidar/pose",
            "input_frame": "map",
            "output_frame": "map",
            "source_child_frame": "base_link",
            "output_child_frame": "base_link_dog",
            "publish_base_alias_tf": True,
            "simulated_body_height_m": 0.55,
            "motion_status_rate_hz": 10.0,
            "max_twist_interval_s": 0.5,
            "body_to_lidar_translation": [0.32028, 0.0, -0.013],
            "pose_to_body_translation": [0.0, 0.0, 0.0],
            "lidar_pose_rate_hz": 20.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.input_frame = str(self.get_parameter("input_frame").value)
        self.output_frame = str(self.get_parameter("output_frame").value)
        self.source_child = str(self.get_parameter("source_child_frame").value)
        self.output_child = str(self.get_parameter("output_child_frame").value)
        self.max_twist_interval = float(self.get_parameter("max_twist_interval_s").value)
        self.body_height = float(self.get_parameter("simulated_body_height_m").value)
        self.body_to_lidar = tuple(
            float(value) for value in self.get_parameter("body_to_lidar_translation").value)
        self.pose_to_body = tuple(self.get_parameter("pose_to_body_translation").value)
        if len(self.pose_to_body) != 3 or not all(map(math.isfinite, self.pose_to_body)):
            raise ValueError("pose_to_body_translation must contain three finite values")
        lidar_pose_rate = float(self.get_parameter("lidar_pose_rate_hz").value)
        status_rate = float(self.get_parameter("motion_status_rate_hz").value)
        if self.max_twist_interval <= 0.0 or status_rate <= 0.0 or lidar_pose_rate <= 0.0:
            raise ValueError("rates and intervals must be positive")
        if len(self.body_to_lidar) != 3 or not all(
                math.isfinite(value) for value in self.body_to_lidar):
            raise ValueError("body_to_lidar_translation must contain three finite values")
        self.lidar_pose_period_ns = round(1e9 / lidar_pose_rate)
        self.last_lidar_pose_stamp_ns = None
        if not math.isfinite(self.body_height) or not 0.2 < self.body_height < 1.0:
            raise ValueError("simulated_body_height_m must be between 0.2 and 1.0 m")

        self.odom_publisher = self.create_publisher(
            Odometry, str(self.get_parameter("odom_topic").value), sensor_qos(10))
        self.lidar_odom_publisher = self.create_publisher(
            Odometry, str(self.get_parameter("lidar_odom_topic").value), sensor_qos(10))
        self.lidar_pose_publisher = self.create_publisher(
            PoseStamped, str(self.get_parameter("lidar_pose_topic").value), 20)
        self.motion_publisher = self.create_publisher(
            String, "/nvblox_robot/motion_status/raw", 10)
        self.pose_subscription = self.create_subscription(
            PoseStamped,
            str(self.get_parameter("input_pose_topic").value),
            self.receive_pose,
            20,
        )
        self.previous = None
        self.rejected = 0
        self.create_timer(1.0 / status_rate, self.publish_motion_status)

        self.static_broadcaster = None
        if bool(self.get_parameter("publish_base_alias_tf").value) and self.source_child != self.output_child:
            self.static_broadcaster = StaticTransformBroadcaster(self)
            alias = TransformStamped()
            alias.header.stamp = self.get_clock().now().to_msg()
            alias.header.frame_id = self.source_child
            alias.child_frame_id = self.output_child
            alias.transform.rotation.w = 1.0
            self.static_broadcaster.sendTransform(alias)

        self.get_logger().info(
            f"adapting {self.get_parameter('input_pose_topic').value} to "
            f"{self.get_parameter('odom_topic').value} in {self.output_frame} -> {self.output_child}")

    def receive_pose(self, message):
        if message.header.frame_id != self.input_frame:
            self.rejected += 1
            if self.rejected == 1 or self.rejected % 100 == 0:
                self.get_logger().error(
                    f"rejecting pose frame {message.header.frame_id!r}; expected {self.input_frame!r}")
            return
        stamp_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        position = (
            float(message.pose.position.x),
            float(message.pose.position.y),
            float(message.pose.position.z),
        )
        try:
            q = normalize_quaternion((
                float(message.pose.orientation.x),
                float(message.pose.orientation.y),
                float(message.pose.orientation.z),
                float(message.pose.orientation.w),
            ))
        except ValueError:
            self.rejected += 1
            return
        if not all(math.isfinite(value) for value in position):
            self.rejected += 1
            return
        position = sensor_position(position, q, self.pose_to_body)
        if self.previous is not None and stamp_ns <= self.previous[0]:
            self.rejected += 1
            return

        linear = angular = (0.0, 0.0, 0.0)
        if self.previous is not None:
            dt = (stamp_ns - self.previous[0]) * 1e-9
            if dt <= self.max_twist_interval:
                linear, angular = body_twist(self.previous[1], self.previous[2], position, q, dt)
        self.previous = stamp_ns, position, q

        odom = Odometry()
        odom.header = message.header
        odom.header.frame_id = self.output_frame
        odom.child_frame_id = self.output_child
        odom.pose.pose = message.pose
        odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = position
        odom.pose.pose.orientation.x = q[0]
        odom.pose.pose.orientation.y = q[1]
        odom.pose.pose.orientation.z = q[2]
        odom.pose.pose.orientation.w = q[3]
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.linear.z = linear
        odom.twist.twist.angular.x, odom.twist.twist.angular.y, odom.twist.twist.angular.z = angular
        self.odom_publisher.publish(odom)
        self.lidar_odom_publisher.publish(odom)

        if (self.last_lidar_pose_stamp_ns is None or
                stamp_ns - self.last_lidar_pose_stamp_ns >= self.lidar_pose_period_ns):
            lidar_position = sensor_position(position, q, self.body_to_lidar)
            lidar_pose = PoseStamped()
            lidar_pose.header.stamp = message.header.stamp
            lidar_pose.header.frame_id = self.output_frame
            lidar_pose.pose.position.x = lidar_position[0]
            lidar_pose.pose.position.y = lidar_position[1]
            lidar_pose.pose.position.z = lidar_position[2]
            lidar_pose.pose.orientation.x = q[0]
            lidar_pose.pose.orientation.y = q[1]
            lidar_pose.pose.orientation.z = q[2]
            lidar_pose.pose.orientation.w = q[3]
            self.lidar_pose_publisher.publish(lidar_pose)
            self.last_lidar_pose_stamp_ns = stamp_ns

    def publish_motion_status(self):
        payload = {
            "PatrolDevice": {
                "Items": {
                    "MotionStatus": {
                        "Height": self.body_height,
                        "Source": "m20_nav_simulation",
                    }
                }
            }
        }
        self.motion_publisher.publish(String(data=json.dumps(payload, separators=(",", ":"))))


def main(args=None):
    rclpy.init(args=args)
    node = LightningSe2Bridge()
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
