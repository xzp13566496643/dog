#!/usr/bin/env python3
"""Compare ROS 2 velocity requests with Gazebo Classic model motion."""

import argparse
import csv
import math
import shutil
import subprocess
import threading
import time
from collections import deque
from contextlib import ExitStack
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy


def stamped_poses(lines, model):
    """Read gazebo.msgs.PosesStamped as printed by `gz topic -e`."""
    block = part = name = None
    stamp = None
    stamp_fields, position, orientation = {}, {}, {}
    for line in lines:
        line = line.rstrip("\r\n")
        if line == "time {":
            block, stamp_fields = "time", {}
        elif line == "pose {":
            block, part, name = "pose", None, None
            position, orientation = {}, {}
        elif line == "}":
            if block == "time":
                stamp = stamp_fields.get("sec", 0) * 1_000_000_000 + stamp_fields.get("nsec", 0)
            elif block == "pose" and name == model and stamp is not None:
                if {"x", "y"} <= position.keys() and {"x", "y", "z", "w"} <= orientation.keys():
                    x, y, z, w = (orientation[key] for key in "xyzw")
                    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
                    pose = (position["x"], position["y"], yaw)
                    if all(map(math.isfinite, pose)):
                        yield stamp, *pose
            block = part = None
        elif block == "time":
            key, sep, value = line.strip().partition(":")
            if sep and key in ("sec", "nsec"):
                stamp_fields[key] = int(value)
        elif block == "pose":
            field = line.strip()
            if field.startswith('name: "') and field.endswith('"'):
                name = field[7:-1]
            if name != model:
                continue
            if field == "position {":
                part = position
            elif field == "orientation {":
                part = orientation
            elif field == "}":
                part = None
            elif part is not None:
                key, sep, value = field.partition(":")
                if sep and key in ("x", "y", "z", "w"):
                    part[key] = float(value)


class PoseVelocity:
    def __init__(self, window_s):
        self.window_ns = round(window_s * 1e9)
        self.poses = deque()

    def update(self, pose):
        stamp, x, y, yaw = pose
        if self.poses:
            gap = stamp - self.poses[-1][0]
            if gap == 0:
                return None
            if gap < 0 or gap > max(500_000_000, 3 * self.window_ns):
                self.poses.clear()
        self.poses.append(pose)
        while len(self.poses) > 1 and stamp - self.poses[1][0] >= self.window_ns:
            self.poses.popleft()
        old_stamp, old_x, old_y, old_yaw = self.poses[0]
        if stamp - old_stamp < self.window_ns:
            return None

        dt = (stamp - old_stamp) * 1e-9
        dyaw = math.remainder(yaw - old_yaw, math.tau)
        mid_yaw = old_yaw + dyaw / 2
        c, s = math.cos(mid_yaw), math.sin(mid_yaw)
        dx, dy = x - old_x, y - old_y
        return (c * dx + s * dy) / dt, (-s * dx + c * dy) / dt, dyaw / dt


def read_gazebo(process, model, window_s, store):
    estimator = PoseVelocity(window_s)
    for pose in stamped_poses(process.stdout, model):
        before = estimator.poses[-1][0] if estimator.poses else None
        velocity = estimator.update(pose)
        if velocity is not None:
            store["actual"] = (time.monotonic(), velocity, pose[0] * 1e-9)
        elif before is not None and len(estimator.poses) == 1 and pose[0] != before:
            store.pop("actual", None)


def read_arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--world", default="m20_simple_building")
    parser.add_argument("--model", default="m20")
    parser.add_argument("--cmd-topic", default="/rl_deploy/cmd_vel")
    parser.add_argument("--effective-topic", default="/rl_deploy/effective_cmd_vel")
    parser.add_argument("--rate", type=float, default=5.0, help="display rate in wall-clock Hz")
    parser.add_argument("--window", type=float, default=0.20, help="Gazebo velocity window in sim seconds")
    parser.add_argument("--duration", type=float, help="stop after this many wall-clock seconds")
    parser.add_argument("--csv", type=Path, help="write a new CSV file, one row per display sample")
    args = parser.parse_args()
    for name in ("rate", "window", "duration"):
        value = getattr(args, name)
        if value is not None and (not math.isfinite(value) or value <= 0.0):
            parser.error(f"--{name} must be finite and positive")
    if not shutil.which("gz"):
        parser.error("Gazebo Classic CLI `gz` was not found")
    return args


def main():
    args = read_arguments()
    store = {}
    sources = ("cmd", "effective", "actual")
    topic = f"/gazebo/{args.world}/pose/info"
    with ExitStack() as stack:
        writer = None
        if args.csv is not None:
            args.csv.parent.mkdir(parents=True, exist_ok=True)
            try:
                stream = stack.enter_context(args.csv.open("x", newline="", buffering=1))
            except FileExistsError:
                print(f"CSV already exists: {args.csv}")
                return 2
            writer = csv.writer(stream)
            writer.writerow(["elapsed_wall_s", "actual_sim_s", *(
                f"{source}_{part}" for source in sources
                for part in ("vx_m_s", "vy_m_s", "wz_rad_s", "age_wall_s"))])

        rclpy.init(args=[])
        node = rclpy.create_node("measure_m20_velocity")
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

        def receive(key, twist):
            store[key] = (time.monotonic(), (twist.linear.x, twist.linear.y, twist.angular.z), None)

        node.create_subscription(Twist, args.cmd_topic, lambda msg: receive("cmd", msg), qos)
        node.create_subscription(TwistStamped, args.effective_topic,
                                 lambda msg: receive("effective", msg.twist), qos)
        process = subprocess.Popen(["gz", "topic", "-e", topic], stdout=subprocess.PIPE, text=True)
        worker = threading.Thread(target=read_gazebo,
                                  args=(process, args.model, args.window, store), daemon=True)
        worker.start()

        start = next_print = time.monotonic()
        print(f"Gazebo model: {args.model} | pose: {topic}", flush=True)
        print(f"cmd: {args.cmd_topic} | effective: {args.effective_topic}", flush=True)
        print(f"All values are (body vx m/s, body vy m/s, yaw wz rad/s). "
              f"Actual: pose difference over ~{args.window:.2f} sim seconds.", flush=True)
        try:
            while rclpy.ok():
                now = time.monotonic()
                if args.duration is not None and now - start >= args.duration:
                    break
                if process.poll() is not None or not worker.is_alive():
                    print("Gazebo pose stream closed. Check that Gazebo is running and the world name is correct.")
                    return 2
                if now >= next_print:
                    snapshot = {key: store.get(key) for key in sources}
                    row = [round(now - start, 4)]
                    actual = snapshot["actual"]
                    row.append(actual[2] if actual and now - actual[0] <= 0.75 else None)
                    labels = []
                    for source in sources:
                        sample = snapshot[source]
                        age = max(0., now - sample[0]) if sample else None
                        values = sample[1] if age is not None and age <= 0.75 else None
                        labels.append(f"{source} " + (" ".join(f"{v:+.3f}" for v in values)
                                                       if values else "-- waiting/stale --"))
                        row.extend([*(values if values else (None, None, None)), age])
                    print(f"{now - start:7.2f}s | " + " | ".join(labels), flush=True)
                    if writer:
                        writer.writerow(row)
                    next_print = now + 1.0 / args.rate
                rclpy.spin_once(node, timeout_sec=min(0.05, max(0., next_print - time.monotonic())))
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            worker.join(timeout=2)
            process.stdout.close()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
