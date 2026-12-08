#!/usr/bin/env python3
"""Flat-ground Gazebo route follower with a rolling LiDAR obstacle snapshot."""

from collections import deque
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String


def angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def heading(q):
    values = np.array([q.x, q.y, q.z, q.w])
    norm = np.linalg.norm(values)
    if not math.isfinite(norm) or norm < 1e-9:
        return math.nan
    x, y, z, w = values / norm
    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def rot(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def rollout(v, w):
    t = np.linspace(0, 1.4, 15)
    if abs(w) < 1e-6:
        return np.column_stack((v*t, np.zeros_like(t), w*t))
    return np.column_stack((v/w*np.sin(w*t), v/w*(1-np.cos(w*t)), w*t))


def clear(arc, obstacles):
    """Test the padded rectangular body footprint over a sampled short arc."""
    for x, y, yaw in arc:
        body = (obstacles - [x, y]) @ rot(yaw)
        if np.any((abs(body[:, 0]) <= .47) & (abs(body[:, 1]) <= .31)):
            return False
    return True


def select_arc(obstacles, aim, forward_speed, turn_only=False):
    bearing = angle(math.atan2(aim[1], aim[0])) if not turn_only else aim[0]
    desired_w = float(np.clip(1.6*bearing, -.45, .45))
    speeds = (0.,) if turn_only or abs(bearing) > .8 else (forward_speed, forward_speed*.5)
    best = None
    for v in speeds:
        turns = (desired_w,) if v == 0 else (desired_w, *map(
            float, np.clip([desired_w-.23, desired_w+.23, 0.], -.45, .45)))
        for w in turns:
            arc = rollout(v, w)
            if not clear(arc, obstacles):
                continue
            residual = abs(angle(bearing-arc[-1, 2])) if v == 0 else (
                np.linalg.norm(arc[-1, :2]-aim) + .12*abs(w-desired_w))
            if best is None or residual < best[0]:
                best = residual, (v, w, arc)
    return None if best is None else best[1]


class LocalPlanner(Node):
    def __init__(self, node_name="se2_sim_local_planner", receive_plain_path=True, default_rate_hz=20.0):
        super().__init__(node_name)
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("body_height_m", .55)
        rate = self.declare_parameter(
            "planner_rate_hz", default_rate_hz,
            ParameterDescriptor(read_only=True, description="Local replanning frequency in Hz")).value
        if not math.isfinite(rate) or rate <= 0.0 or not 1 <= 1e9 / rate < 2**63:
            raise ValueError("planner_rate_hz must give a valid ROS timer period")
        self.frame = self.get_parameter("map_frame").value
        self.body_height = self.get_parameter("body_height_m").value
        self.poses = deque(maxlen=64)
        self.route, self.cloud = None, None
        self.progress = 0
        self.route_state = "no_path"
        self.last_status = None
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        if receive_plain_path:
            self.create_subscription(Path, "/se2_global/path", self.receive_path, retained)
        self.create_subscription(Odometry, "/nvblox_lio/odom", self.receive_pose,
                                 qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "/nvblox_lio/body_cloud", self.receive_cloud,
                                 qos_profile_sensor_data)
        self.command = self.create_publisher(TwistStamped, "/se2_scan/cmd_vel_stamped",
                                             qos_profile_sensor_data)
        self.status = self.create_publisher(String, "/m20_nav/local_status", retained)
        self.local_path = self.create_publisher(Path, "/m20_nav/local_path", 1)
        self.obstacles = self.create_publisher(PointCloud2, "/m20_nav/local_obstacles",
                                               qos_profile_sensor_data)
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(f"local planner update rate: {rate:g} Hz")

    def receive_pose(self, msg):
        if msg.header.frame_id != self.frame or msg.child_frame_id != "base_link_dog":
            return
        p = msg.pose.pose
        row = np.array([p.position.x, p.position.y, p.position.z, heading(p.orientation)])
        t = stamp(msg.header)
        if not np.isfinite(row).all() or t <= 0:
            return
        if self.poses:
            old_t, _, old = self.poses[-1]
            if t < old_t or np.linalg.norm(row[:2]-old[:2]) > .45:
                self.poses.clear()
                self.route, self.cloud = None, None
                self.route_state = "pose_reset"
            elif t == old_t:
                return
        self.poses.append((t, time.monotonic(), row))

    def receive_cloud(self, msg):
        if msg.header.frame_id != "base_link_dog" or stamp(msg.header) <= 0:
            self.cloud = None
            return
        pts = point_cloud2.read_points(msg, field_names=("x", "y", "z"))
        a = np.column_stack([pts[k] for k in "xyz"])
        a = a[np.isfinite(a).all(axis=1)]
        self.cloud = (stamp(msg.header), time.monotonic(), a) if len(a) >= 30 else None

    def receive_path(self, msg):
        self.progress = 0
        self.route = None
        self.route_state = "no_path"
        if not msg.poses or msg.header.frame_id != self.frame:
            return
        rows = np.asarray([[p.pose.position.x, p.pose.position.y, p.pose.position.z,
                            heading(p.pose.orientation)] for p in msg.poses])
        if not np.isfinite(rows).all():
            self.route_state = "invalid_path"
            return
        if np.ptp(rows[:, 2]) > .25:
            self.route_state = "stairs_not_supported"
            return
        self.route = rows
        self.route_state = "tracking"

    def snapshot(self, now):
        if not self.poses or now-self.poses[-1][1] > .50:
            return "stale_pose", None, None
        if self.cloud is None or now-self.cloud[1] > .50:
            return "stale_cloud", None, None
        t, _, pts = self.cloud
        nearest = min(self.poses, key=lambda row: abs(row[0]-t))
        if abs(nearest[0]-t) > .23 or abs(self.poses[-1][0]-t) > .45:
            return "unsynchronized_cloud", None, None
        pose = self.poses[-1][2]
        scan_pose = nearest[2]
        # Gazebo flat-floor snapshot. Exclude floor and returns above the
        # model's envelope; keep the rolling obstacle points in the map frame.
        area = (np.linalg.norm(pts[:, :2], axis=1) < 2.6)
        band = (pts[:, 2] > -.44) & (pts[:, 2] < .50)
        hits = pts[area & band]
        world = np.column_stack((hits[:, :2] @ rot(scan_pose[3]).T + scan_pose[:2],
                                 hits[:, 2] + scan_pose[2]))
        return None, pose, world

    def track(self, pose, obstacle_xy):
        ref = self.route
        goal = ref[-1]
        goal_dist = np.linalg.norm(goal[:2]-pose[:2])
        if goal_dist <= .15:
            if abs(goal[2]-(pose[2]-self.body_height)) > .20:
                return "goal_height_mismatch", None
            err = angle(goal[3]-pose[3])
            return ("arrived", None) if abs(err) < .15 else (
                "align_goal", select_arc(obstacle_xy, [err], 0., turn_only=True))
        # Search nearby ordered samples only to avoid jumping across crossings.
        candidates = ref[self.progress:self.progress+14, :2]
        closest = int(np.argmin(np.linalg.norm(candidates-pose[:2], axis=1)))
        if np.linalg.norm(candidates[closest]-pose[:2]) > .65:
            return "off_path", None
        self.progress += closest
        aim_index = self.progress
        while aim_index+1 < len(ref) and np.linalg.norm(ref[aim_index, :2]-pose[:2]) < .40:
            aim_index += 1
        aim = (ref[aim_index, :2]-pose[:2]) @ rot(pose[3])
        chosen = select_arc(obstacle_xy, aim, float(np.clip(goal_dist*.65, .06, .15)))
        return ("tracking", chosen) if chosen is not None else ("blocked", None)

    def tick(self):
        now = time.monotonic()
        state, pose, points = self.snapshot(now)
        choice = None
        if state is None:
            if self.obstacles.get_subscription_count():
                msg = PointCloud2().header
                msg.frame_id = self.frame
                msg.stamp = self.get_clock().now().to_msg()
                self.obstacles.publish(point_cloud2.create_cloud_xyz32(msg, points))
            if self.route is None:
                state = self.route_state
            else:
                state, choice = self.track(pose, self.local_obstacles(pose, points))
                if state == "arrived":
                    self.route = None
                    self.route_state = "arrived"
        if state == "align_goal" and choice is None:
            state = "blocked"
        cmd = TwistStamped()
        cmd.header.frame_id = "base_link_dog"
        cmd.header.stamp = self.get_clock().now().to_msg()
        path = Path()
        path.header.frame_id = self.frame
        path.header.stamp = cmd.header.stamp
        if choice is not None:
            cmd.twist.linear.x, cmd.twist.linear.y, cmd.twist.angular.z, arc = self.command_parts(choice)
            for xy in arc[:, :2] @ rot(pose[3]).T + pose[:2]:
                p = PoseStamped()
                p.header = path.header
                p.pose.position.x, p.pose.position.y = map(float, xy)
                p.pose.position.z = float(self.route[self.progress, 2]+.04)
                p.pose.orientation.w = 1.
                path.poses.append(p)
        self.command.publish(cmd)
        self.local_path.publish(path)
        if state != self.last_status:
            self.last_status = state
            self.get_logger().info(f"local planner: {state}")
            self.status.publish(String(data=json.dumps({"state": state})))

    def local_obstacles(self, pose, points):
        return (points[:, :2]-pose[:2]) @ rot(pose[3])

    def command_parts(self, choice):
        v, w, arc = choice
        return v, 0., w, arc


def main():
    rclpy.init()
    node = LocalPlanner()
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
