#!/usr/bin/env python3
"""Bridge Gazebo ros2_control state/effort to the official M20 RL DDS API."""

import math
import rclpy
from drdds.msg import ImuData, JointsData
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState


class M20RLGazeboBridge(Node):
    JOINT_TELEMETRY_PERIOD_NS = 5_000_000

    JOINTS = (
        "fl_hipx_joint", "fl_hipy_joint", "fl_knee_joint", "fl_wheel_joint",
        "fr_hipx_joint", "fr_hipy_joint", "fr_knee_joint", "fr_wheel_joint",
        "hl_hipx_joint", "hl_hipy_joint", "hl_knee_joint", "hl_wheel_joint",
        "hr_hipx_joint", "hr_hipy_joint", "hr_knee_joint", "hr_wheel_joint",
    )
    JOINT_DIR = (
        1.0, 1.0, -1.0, 1.0,
        1.0, -1.0, 1.0, -1.0,
        -1.0, 1.0, -1.0, 1.0,
        -1.0, -1.0, 1.0, -1.0,
    )
    POS_OFFSET_DEG = (
        -25.0, 229.0, 160.0, 0.0,
        25.0, -131.0, -200.0, 0.0,
        -25.0, -229.0, -160.0, 0.0,
        25.0, 131.0, 200.0, 0.0,
    )
    def __init__(self):
        super().__init__("m20_rl_gazebo_bridge")
        self._last_joint_stamp_ns = None

        self._joints_pub = self.create_publisher(JointsData, "/JOINTS_DATA", 10)
        self._imu_pub = self.create_publisher(
            ImuData, "/IMU_DATA", qos_profile_sensor_data
        )
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10)
        self.create_subscription(Imu, "/IMU", self._on_imu, qos_profile_sensor_data)

    @staticmethod
    def _rpy_from_quaternion(x, y, z, w):
        norm = math.sqrt(x * x + y * y + z * z + w * w)
        if norm <= 0.0 or not math.isfinite(norm):
            return None
        x, y, z, w = x / norm, y / norm, z / norm, w / norm
        roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
        pitch_term = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
        pitch = math.asin(pitch_term)
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        return roll, pitch, yaw

    def _on_imu(self, message):
        rpy = self._rpy_from_quaternion(
            message.orientation.x,
            message.orientation.y,
            message.orientation.z,
            message.orientation.w,
        )
        if rpy is None:
            return
        output = ImuData()
        output.header.frame_id = 0
        output.header.stamp = message.header.stamp
        output.data.roll = math.degrees(rpy[0])
        output.data.pitch = math.degrees(rpy[1])
        output.data.yaw = math.degrees(rpy[2])
        output.data.omega_x = message.angular_velocity.x
        output.data.omega_y = message.angular_velocity.y
        output.data.omega_z = message.angular_velocity.z
        output.data.acc_x = message.linear_acceleration.x
        output.data.acc_y = message.linear_acceleration.y
        output.data.acc_z = message.linear_acceleration.z
        self._imu_pub.publish(output)

    def _on_joints(self, message):
        if len(message.name) != len(message.position) or len(message.name) != len(message.velocity):
            return

        stamp_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        if self._last_joint_stamp_ns is not None:
            elapsed_ns = stamp_ns - self._last_joint_stamp_ns
            if 0 <= elapsed_ns < self.JOINT_TELEMETRY_PERIOD_NS:
                return

        position_by_name = dict(zip(message.name, message.position))
        velocity_by_name = dict(zip(message.name, message.velocity))
        effort_by_name = dict(zip(message.name, message.effort))
        if not all(name in position_by_name and name in velocity_by_name for name in self.JOINTS):
            return

        raw_position = [position_by_name[name] for name in self.JOINTS]
        raw_velocity = [velocity_by_name[name] for name in self.JOINTS]
        raw_effort = [effort_by_name.get(name, 0.0) for name in self.JOINTS]
        if not all(math.isfinite(value) for value in raw_position + raw_velocity + raw_effort):
            return
        self._last_joint_stamp_ns = stamp_ns

        telemetry = JointsData()
        telemetry.header.frame_id = 0
        telemetry.header.stamp = message.header.stamp
        for index, joint in enumerate(telemetry.data.joints_data):
            offset = math.radians(self.POS_OFFSET_DEG[index])
            direction = self.JOINT_DIR[index]
            joint.name = [32, 32, 32, 32]
            joint.data_id = 0
            joint.status_word = 1
            joint.position = (raw_position[index] - offset) * direction
            joint.velocity = raw_velocity[index] * direction
            joint.torque = raw_effort[index] * direction
            joint.motion_temp = 40.0
            joint.driver_temp = 45.0
        self._joints_pub.publish(telemetry)


def main(args=None):
    rclpy.init(args=args)
    node = M20RLGazeboBridge()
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
