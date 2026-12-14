#!/usr/bin/env python3
"""Dispatch ASA terrain segments to Gazebo local controllers."""

from dataclasses import dataclass
import json
import math
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry, Path
from nav2_msgs.action import FollowPath
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String


MPPI_PATH_SPACING_M = 0.05
TERRAIN_TYPES = ("flat", "stair_up", "stair_down")


@dataclass(frozen=True)
class RouteSegment:
    start_m: float
    end_m: float
    mode: dict
    poses: np.ndarray

    @property
    def terrain(self):
        return self.mode["terrain"]


def interpolate_pose(a, b, ratio):
    yaw_delta = math.remainder(float(b[3] - a[3]), math.tau)
    return np.r_[a[:3] + ratio * (b[:3] - a[:3]), a[3] + ratio * yaw_delta]


def segment_poses(poses, distance, start, end):
    """Clip at XY arc distances while preserving Z and in-place turns."""
    first = 0 if start == 0 else int(np.searchsorted(distance, start, side="right")) - 1
    stop = int(np.searchsorted(distance, end, side="right"))

    def at(index, meters):
        ratio = (meters - distance[index]) / (distance[index + 1] - distance[index])
        return interpolate_pose(poses[index], poses[index + 1], ratio)

    # A turn exactly at a boundary belongs to the preceding segment. The
    # following segment starts at the same position, with the post-turn yaw.
    clipped = [at(first, start) if start > distance[first] else poses[first]]
    clipped.extend(poses[first + 1:stop])
    if end > distance[stop - 1]:
        clipped.append(at(stop - 1, end))
    return np.asarray(clipped)


def route_data(doc, frame):
    if doc.get("schema") != 1 or doc.get("frame_id") != frame:
        raise ValueError("invalid ASA route frame or schema")
    stamp = doc["stamp"]
    if (not isinstance(stamp, list) or len(stamp) != 2 or
            any(type(value) is not int for value in stamp) or
            stamp[0] < 0 or not 0 <= stamp[1] < 10**9):
        raise ValueError("invalid ASA route timestamp")
    rows, modes = doc["poses"], doc["modes"]
    if not isinstance(rows, list) or not isinstance(modes, list):
        raise ValueError("invalid ASA pose or mode list")
    if not rows and not modes:
        return tuple(stamp), ()
    a = np.asarray(rows, dtype=np.float64)
    if a.ndim != 2 or a.shape[0] < 2 or a.shape[1] != 4 or not np.isfinite(a).all():
        raise ValueError("invalid ASA path geometry")
    # The distances in ASA modes are horizontal arc length, not 3D length.
    distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(a[:, :2], axis=0), axis=1))]
    length = float(distance[-1])
    segments = []
    start = 0.
    for index, mode in enumerate(modes):
        if not isinstance(mode, dict) or mode.get("terrain") not in TERRAIN_TYPES:
            raise ValueError("invalid ASA route terrain")
        bounds = [mode.get(key) for key in ("start_m", "end_m")]
        if any(type(value) not in (float, int) or not math.isfinite(value) for value in bounds):
            raise ValueError("invalid ASA terrain segment bounds")
        given_start, end = map(float, bounds)
        if not math.isclose(given_start, start, abs_tol=1e-6, rel_tol=0.):
            raise ValueError("ASA terrain segments overlap or have gaps")
        if index == len(modes) - 1 and math.isclose(end, length, abs_tol=1e-6, rel_tol=0.):
            end = length
        if end < start or end > length or (end == start and len(modes) > 1):
            raise ValueError("invalid ASA terrain segment length")
        segments.append(RouteSegment(start, end, dict(mode), segment_poses(a, distance, start, end)))
        start = end
    if not segments or start != length:
        raise ValueError("ASA terrain segments do not cover the whole route")
    return tuple(stamp), tuple(segments)


def resample_path(poses, max_spacing=MPPI_PATH_SPACING_M):
    """Split long segments without shortcutting the route or losing turn poses."""
    result = [poses[0]]
    for start, end in zip(poses, poses[1:]):
        segments = max(1, math.ceil(np.linalg.norm(end[:3] - start[:3]) / max_spacing))
        for step in range(1, segments):
            result.append(interpolate_pose(start, end, step / segments))
        result.append(end)
    return np.asarray(result)


def obstacle_points(points, lidar_z_in_body):
    z = points[:, 2] + lidar_z_in_body
    return points[np.isfinite(points).all(axis=1) & (z > -.44) & (z < .50)]


class MppiSegmentController:
    """Shared implementation behind both local control interfaces today.

    A backend starts a segment and returns a ROS action future, whose goal
    handle supports result and cancellation. It uses the common raw velocity
    interface. Only the selected backend may command motion.
    """

    backend = "mppi"

    def __init__(self, follow):
        self.follow = follow

    def ready(self):
        return self.follow.server_is_ready()

    def start(self, segment, frame, stamp):
        path = Path()
        path.header.frame_id = frame
        # ASA reports wall time, but the Nav2 TF lookups use sim time.
        path.header.stamp = stamp
        for x, y, z, yaw in resample_path(segment.poses):
            p = PoseStamped()
            p.header = path.header
            p.pose.position.x, p.pose.position.y, p.pose.position.z = map(float, (x, y, z))
            p.pose.orientation.z = math.sin(yaw / 2)
            p.pose.orientation.w = math.cos(yaw / 2)
            path.poses.append(p)
        goal = FollowPath.Goal(path=path, controller_id="FollowPath", goal_checker_id="goal_checker")
        return self.follow.send_goal_async(goal)


class FlatController(MppiSegmentController):
    interface = "flat"
    fallback = False


class StairController(MppiSegmentController):
    """Replace this backend when a stair controller or policy is available."""

    interface = "stair"
    fallback = True


class MppiAdapter(Node):
    def __init__(self):
        super().__init__("se2_mppi_adapter")
        self.frame = self.declare_parameter("map_frame", "map").value
        self.lidar_z = self.declare_parameter("lidar_z_in_body_m", -.013).value
        self.route_stamp = None
        self.generation = 0
        self.segments = ()
        self.segment_index = 0
        self.goal_handle = None
        self.handle_generation = None
        self.sending = False
        self.cancelling = False
        self.reason = "no_path"
        self.odom_at = self.scan_at = self.command_at = -math.inf
        self.previous_odom = None
        self.command = Twist()
        self.last_status = None

        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/se2_global/navigation_route", self.receive_route, retained)
        self.create_subscription(Odometry, "/nvblox_lio/odom", self.receive_odom,
                                 qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "/sim/front_lidar/points_filtered",
                                 self.receive_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, "/m20_nav/mppi_raw_cmd_vel", self.receive_command,
                                 qos_profile_sensor_data)
        # Humble's Nav2 odometry subscriber uses default reliable QoS. The
        # Lightning bridge has a best-effort sensor publisher.
        self.odom = self.create_publisher(Odometry, "/m20_nav/mppi_odom", 10)
        self.obstacles = self.create_publisher(PointCloud2, "/m20_nav/mppi_obstacles",
                                               qos_profile_sensor_data)
        self.output = self.create_publisher(TwistStamped, "/se2_scan/cmd_vel_stamped",
                                            qos_profile_sensor_data)
        self.status = self.create_publisher(String, "/m20_nav/local_status", retained)
        follow = ActionClient(self, FollowPath, "/follow_path")
        flat = FlatController(follow)
        stair = StairController(follow)
        self.controllers = {"flat": flat, "stair_up": stair, "stair_down": stair}
        # A paused Gazebo clock must not keep a previously sent command alive.
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.05, self.tick, clock=self.wall_clock)

    def invalidate(self, reason):
        self.generation += 1
        self.segments = ()
        self.segment_index = 0
        self.reason = reason
        self.command_at = -math.inf
        self.cancel_active()

    def receive_route(self, msg):
        try:
            stamp, segments = route_data(json.loads(msg.data), self.frame)
        except (ValueError, TypeError, KeyError, AttributeError) as error:
            self.get_logger().warning(f"MPPI route rejected: {error}")
            self.invalidate("mppi_invalid_path")
            return
        if self.route_stamp is not None and stamp <= self.route_stamp:
            return
        self.route_stamp = stamp
        self.invalidate("no_path")
        if segments:
            self.segments = segments
            self.reason = "mppi_waiting_inputs"

    def receive_odom(self, msg):
        if msg.header.frame_id != self.frame or msg.child_frame_id != "base_link_dog":
            return
        p = msg.pose.pose.position
        t = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        xy = np.array([p.x, p.y])
        if t <= 0 or not np.isfinite([p.x, p.y, p.z]).all():
            return
        if self.previous_odom is not None:
            old_t, old_xy = self.previous_odom
            if t < old_t or np.linalg.norm(xy - old_xy) > .45:
                self.invalidate("mppi_pose_reset")
            elif t == old_t:
                return
        self.previous_odom = (t, xy)
        self.odom_at = time.monotonic()
        self.odom.publish(msg)

    def receive_scan(self, msg):
        if msg.header.frame_id != "front_lidar_link":
            return
        try:
            xyz = point_cloud2.read_points(msg, field_names=("x", "y", "z"))
            xyz = np.column_stack([xyz[name].reshape(-1) for name in ("x", "y", "z")])
        except (ValueError, TypeError, AssertionError):
            return
        if np.count_nonzero(np.isfinite(xyz).all(axis=1)) < 30:
            return
        points = obstacle_points(xyz, self.lidar_z)
        # Keep the original sensor frame and timestamp for costmap raycasting.
        self.obstacles.publish(point_cloud2.create_cloud_xyz32(msg.header, points))
        self.scan_at = time.monotonic()

    def send_goal(self, segment, controller):
        generation = self.generation
        index = self.segment_index
        if controller.fallback:
            self.get_logger().warning(
                f"{segment.terrain} segment {index + 1}/{len(self.segments)} uses the flat MPPI/RL fallback")
        future = controller.start(segment, self.frame, self.get_clock().now().to_msg())
        self.sending = True
        future.add_done_callback(lambda result: self.goal_response(result, generation, index))

    def goal_response(self, future, generation, index):
        self.sending = False
        try:
            handle = future.result()
        except Exception as error:
            self.get_logger().error(f"MPPI action request failed: {error}")
            handle = None
        if handle is None or not handle.accepted:
            if generation == self.generation:
                self.invalidate("mppi_goal_rejected")
            return
        self.goal_handle = handle
        self.handle_generation = generation
        self.command_at = -math.inf
        handle.get_result_async().add_done_callback(lambda result: self.goal_result(result, generation, index))
        if generation != self.generation:
            self.cancel_active()

    def cancel_active(self):
        if self.goal_handle is not None and not self.cancelling:
            self.cancelling = True
            self.goal_handle.cancel_goal_async()

    def goal_result(self, future, generation, index):
        self.goal_handle = None
        self.handle_generation = None
        self.cancelling = False
        self.command_at = -math.inf
        if generation != self.generation or index != self.segment_index:
            return
        try:
            success = future.result().status == GoalStatus.STATUS_SUCCEEDED
        except Exception:
            success = False
        if not success:
            self.invalidate("mppi_aborted")
        elif index + 1 == len(self.segments):
            self.invalidate("arrived")
        else:
            self.segment_index += 1
            self.reason = "mppi_waiting_inputs"

    def receive_command(self, msg):
        v = (msg.linear.x, msg.linear.y, msg.angular.z)
        if (self.goal_handle is not None and self.handle_generation == self.generation
                and all(map(math.isfinite, v)) and msg.linear.z == 0.
                and msg.angular.x == 0. and msg.angular.y == 0.):
            self.command, self.command_at = msg, time.monotonic()

    def tick(self):
        now = time.monotonic()
        state = self.reason
        command = Twist()
        segment = self.segments[self.segment_index] if self.segments else None
        controller = self.controllers.get(segment.terrain) if segment is not None else None
        if segment is not None:
            if now - self.odom_at > .50:
                state = "stale_pose"
            elif now - self.scan_at > .50:
                state = "stale_cloud"
            elif controller is None:
                state = "waiting_for_backend"
            elif self.goal_handle is None:
                state = "mppi_waiting_action"
                if not self.sending and controller.ready():
                    try:
                        self.send_goal(segment, controller)
                    except Exception as error:
                        self.get_logger().error(f"Controller could not start segment: {error}")
                        self.invalidate("mppi_goal_rejected")
                        state = self.reason
            elif self.handle_generation != self.generation:
                state = "mppi_waiting_cancel"
            elif now - self.command_at > .22:
                state = "mppi_waiting_command"
            else:
                state = "tracking"
                command = self.command
        # Never send a command cached before a stale-input interval.
        if state in ("stale_pose", "stale_cloud"):
            self.command_at = -math.inf
        out = TwistStamped()
        out.header.frame_id = "base_link_dog"
        out.header.stamp = self.get_clock().now().to_msg()
        out.twist = command
        self.output.publish(out)
        status = {"state": state, "backend": controller.backend if controller else "mppi",
                  "control_interface": controller.interface if controller else None,
                  "fallback": controller.fallback if controller else False,
                  "terrain": segment.terrain if segment else None,
                  "segment_index": self.segment_index + 1 if self.segments else None,
                  "segment_count": len(self.segments)}
        if status != self.last_status:
            self.last_status = status
            self.status.publish(String(data=json.dumps(status)))
            context = (f" {status['terrain']} {status['segment_index']}/{status['segment_count']}"
                       if self.segments else "")
            self.get_logger().info(f"MPPI{context}: {state}")


def main():
    rclpy.init()
    node = MppiAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.invalidate("mppi_stopping")
            node.tick()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
