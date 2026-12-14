#!/usr/bin/env python3
"""Spawn, move and remove a collidable test box in the existing M20 world."""

import argparse
from bisect import bisect_right
import math
import re
import signal
import time

import rclpy
from gazebo_msgs.srv import DeleteEntity, SetEntityState, SpawnEntity
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock


DEFAULT_POINTS = [(1.65, -1.1), (1.65, 1.1)]


class Path:
    """Piecewise linear XY waypoints sampled by distance, not wall time."""

    def __init__(self, points, mode):
        self.points = list(points)
        if mode == "pingpong":
            self.points.extend(self.points[-2::-1])
        elif mode == "loop" and self.points[-1] != self.points[0]:
            self.points.append(self.points[0])
        self.repeat = mode != "once"
        self.lengths = [0.]
        for first, second in zip(self.points, self.points[1:]):
            distance = math.dist(first, second)
            if not math.isfinite(distance) or distance <= 0.:
                raise ValueError("consecutive waypoints must be distinct and finite")
            self.lengths.append(self.lengths[-1] + distance)

    def at(self, distance):
        total = self.lengths[-1]
        if self.repeat:
            distance %= total
        elif distance >= total:
            return self.points[-1]
        index = bisect_right(self.lengths, distance) - 1
        fraction = (distance - self.lengths[index]) / (self.lengths[index+1] - self.lengths[index])
        a, b = self.points[index:index+2]
        return tuple(left + fraction * (right - left) for left, right in zip(a, b))


def box_sdf(name, size):
    """Use the same geometry for ODE collisions and the orange visual."""
    x, y, z = size
    dims = f"{x} {y} {z}"
    mass = 2.
    return f'''<sdf version="1.6">
  <model name="{name}">
    <static>false</static>
    <link name="box_link">
      <kinematic>true</kinematic>
      <gravity>false</gravity>
      <inertial>
        <mass>{mass}</mass>
        <inertia>
          <ixx>{mass*(y*y+z*z)/12}</ixx><iyy>{mass*(x*x+z*z)/12}</iyy><izz>{mass*(x*x+y*y)/12}</izz>
        </inertia>
      </inertial>
      <collision name="collision"><geometry><box><size>{dims}</size></box></geometry></collision>
      <visual name="visual">
        <geometry><box><size>{dims}</size></box></geometry>
        <material><ambient>1 0.42 0.04 1</ambient><diffuse>1 0.42 0.04 1</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>'''


class SimulationClock:
    def __init__(self):
        self.last_ns = None
        self.elapsed = 0.

    def receive(self, msg):
        ns = msg.clock.sec * 10**9 + msg.clock.nanosec
        if self.last_ns is not None:
            self.elapsed += max(0, ns - self.last_ns) * 1e-9
        self.last_ns = ns


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--name", default="moving_box", help="Gazebo entity name")
    parser.add_argument("--point", nargs=2, type=float, action="append", metavar=("X", "Y"),
                        help="waypoint in Gazebo world metres, repeat at least twice")
    parser.add_argument("--mode", choices=("pingpong", "loop", "once"), default="pingpong",
                        help="once stops moving at the last point and stays visible")
    parser.add_argument("--speed", type=float, default=.5, help="speed in m/s of simulation time (0: stand still)")
    parser.add_argument("--delay", type=float, default=0., help="simulation seconds to wait before spawning")
    parser.add_argument("--visible-for", type=float, default=0.,
                        help="simulation seconds to keep the box, 0: until Ctrl+C")
    parser.add_argument("--size", nargs=3, type=float, default=(.6, .6, .9), metavar=("X", "Y", "Z"),
                        help="box dimensions in metres")
    parser.add_argument("--base-z", type=float, default=0., help="height of the bottom of the box")
    parser.add_argument("--rate", type=float, default=20., help="pose updates per simulated second")
    args = parser.parse_args(argv)
    if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]*", args.name):
        parser.error("--name must start with a letter and use only letters, numbers, underscores or hyphens")
    if any(not math.isfinite(v) or v < 0. for v in (args.speed, args.delay, args.visible_for)):
        parser.error("--speed, --delay and --visible-for must be finite and nonnegative")
    if any(not math.isfinite(v) or v <= 0. for v in (*args.size, args.rate)) or not math.isfinite(args.base_z):
        parser.error("--size and --rate must be finite and positive; --base-z must be finite")
    points = [tuple(p) for p in args.point] if args.point is not None else DEFAULT_POINTS
    if len(points) < 2 or any(not math.isfinite(v) for p in points for v in p):
        parser.error("provide at least two finite waypoints")
    try:
        return args, Path(points, args.mode)
    except ValueError as error:
        parser.error(str(error))


def set_pose(pose, xy, z):
    pose.position.x, pose.position.y = xy
    pose.position.z = z
    pose.orientation.w = 1.


def main(argv=None):
    args, path = parse_args(argv)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node(f"obstacle_{args.name.replace('-', '_')}")
    stop = False

    def interrupt(_signum, _frame):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    clock = SimulationClock()
    node.create_subscription(Clock, "/clock", clock.receive, qos_profile_sensor_data)
    spawn = node.create_client(SpawnEntity, "/spawn_entity")
    move = node.create_client(SetEntityState, "/gazebo/set_entity_state")
    delete = node.create_client(DeleteEntity, "/delete_entity")
    owned = False
    code = 0

    def call(client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=6.)
        if not future.done():
            raise RuntimeError(f"timed out calling {client.srv_name}")
        response = future.result()
        if not response.success:
            raise RuntimeError(getattr(response, "status_message", "") or f"{client.srv_name} failed")

    try:
        for client in (spawn, move, delete):
            deadline = time.monotonic() + 10.
            while not stop and not client.wait_for_service(timeout_sec=.25):
                if time.monotonic() >= deadline:
                    raise RuntimeError(f"{client.srv_name} unavailable; start or restart the M20 Gazebo world")
        delay_from = clock.elapsed
        while not stop and clock.elapsed - delay_from < args.delay:
            rclpy.spin_once(node, timeout_sec=.10)
        if stop:
            return 0

        z = args.base_z + args.size[2] / 2.
        request = SpawnEntity.Request(name=args.name, xml=box_sdf(args.name, args.size), reference_frame="world")
        set_pose(request.initial_pose, path.points[0], z)
        call(spawn, request)
        owned = True
        node.get_logger().info(f"Spawned {args.name}, {args.mode}, {args.speed:g} m/s (sim time)")

        request = SetEntityState.Request()
        request.state.name = args.name
        request.state.reference_frame = "world"
        started = clock.elapsed
        last_update = started
        last_point = path.points[0]
        while not stop:
            rclpy.spin_once(node, timeout_sec=.05)
            now = clock.elapsed
            if stop or (args.visible_for > 0. and now - started >= args.visible_for):
                break
            if now - last_update + 1e-9 < 1. / args.rate:
                continue
            last_update = now
            point = path.at((now - started) * args.speed)
            if point != last_point:
                set_pose(request.state.pose, point, z)
                call(move, request)
                last_point = point
    except RuntimeError as error:
        node.get_logger().error(str(error))
        code = 1
    finally:
        if owned:
            try:
                call(delete, DeleteEntity.Request(name=args.name))
                node.get_logger().info(f"Removed {args.name}")
            except RuntimeError as error:
                node.get_logger().error(f"Could not remove {args.name}: {error}")
                code = 1
        node.destroy_node()
        rclpy.shutdown()
    return code


if __name__ == "__main__":
    raise SystemExit(main())
