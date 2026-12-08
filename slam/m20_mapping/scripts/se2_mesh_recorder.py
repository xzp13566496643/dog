#!/usr/bin/env python3
"""Accumulate incremental nvblox Mesh updates and save a global SE(2) mesh."""

import math
import os
from pathlib import Path
import tempfile
import threading

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nvblox_msgs.msg import Mesh
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger


def block_arrays(block):
    vertices = np.asarray(
        [(point.x, point.y, point.z) for point in block.vertices], dtype=np.float32
    ).reshape(-1, 3)
    triangles = np.asarray(block.triangles, dtype=np.int32)
    if triangles.size % 3:
        raise ValueError("mesh block has an incomplete triangle")
    triangles = triangles.reshape(-1, 3)
    if not np.isfinite(vertices).all():
        raise ValueError("mesh block contains non-finite vertices")
    if triangles.size and (
            int(triangles.min()) < 0 or int(triangles.max()) >= len(vertices)):
        raise ValueError("mesh block triangle index is out of range")
    return vertices, triangles


class MeshAccumulator:
    def __init__(self):
        self.blocks = {}
        self.trajectory = []
        self.frame = None
        self.block_size_m = None
        self.mesh_messages = 0
        self.deleted_blocks = 0
        self.rejected_messages = 0
        self.last_pose_stamp = None

    def update_mesh(self, message):
        if len(message.block_indices) != len(message.blocks):
            self.rejected_messages += 1
            raise ValueError("mesh block/index count mismatch")
        if not math.isfinite(message.block_size_m) or message.block_size_m <= 0.0:
            self.rejected_messages += 1
            raise ValueError("invalid mesh block size")
        if not message.header.frame_id:
            self.rejected_messages += 1
            raise ValueError("mesh frame is empty")
        if self.frame is not None and message.header.frame_id != self.frame:
            self.rejected_messages += 1
            raise ValueError(
                f"mesh frame changed from {self.frame!r} to {message.header.frame_id!r}")
        if self.block_size_m is not None and not math.isclose(
                message.block_size_m, self.block_size_m, rel_tol=1e-6, abs_tol=1e-7):
            self.rejected_messages += 1
            raise ValueError("mesh block size changed")

        updates = []
        for index, block in zip(message.block_indices, message.blocks):
            updates.append(((int(index.x), int(index.y), int(index.z)), block_arrays(block)))

        if message.clear:
            self.blocks.clear()
        self.frame = message.header.frame_id
        self.block_size_m = float(message.block_size_m)
        for key, (vertices, triangles) in updates:
            if len(triangles):
                self.blocks[key] = (vertices.copy(), triangles.copy())
            else:
                if key in self.blocks:
                    self.deleted_blocks += 1
                self.blocks.pop(key, None)
        self.mesh_messages += 1

    def update_pose(self, message):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        p = message.pose.position
        q = message.pose.orientation
        row = np.asarray(
            [stamp, p.x, p.y, p.z, q.x, q.y, q.z, q.w], dtype=np.float64)
        if not np.isfinite(row).all() or stamp < 0.0:
            return False
        qnorm = np.linalg.norm(row[4:])
        if qnorm < 1e-9:
            return False
        if self.last_pose_stamp is not None and stamp <= self.last_pose_stamp:
            return False
        row[4:] /= qnorm
        self.trajectory.append(row)
        self.last_pose_stamp = stamp
        return True

    def snapshot(self):
        keys = sorted(self.blocks)
        if not keys:
            raise ValueError("no nvblox mesh blocks have been received")
        if not self.trajectory:
            raise ValueError("no Lightning pose samples have been received")
        arrays = {
            "keys": np.asarray(keys, dtype=np.int32).reshape(-1, 3),
            "trajectory": np.asarray(self.trajectory, dtype=np.float64).reshape(-1, 8),
            "block_size_m": np.asarray(self.block_size_m, dtype=np.float32),
            "frame": np.asarray(self.frame),
        }
        for number, key in enumerate(keys):
            vertices, triangles = self.blocks[key]
            arrays[f"v{number}"] = vertices.copy()
            arrays[f"t{number}"] = triangles.copy()
        return arrays


def save_npz_atomic(path, arrays):
    path = Path(path).expanduser().resolve()
    if path.suffix != ".npz":
        raise ValueError("output_path must end in .npz")
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(
                mode="wb", prefix=path.name + ".", suffix=".tmp",
                dir=path.parent, delete=False) as stream:
            temporary = Path(stream.name)
            np.savez_compressed(stream, **arrays)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()
    return path


class Se2MeshRecorder(Node):
    def __init__(self):
        super().__init__("se2_mesh_recorder")
        self.declare_parameter("mesh_topic", "/nvblox_node/mesh")
        self.declare_parameter("pose_topic", "/lightning/current_pose")
        self.declare_parameter(
            "output_path", "map/runs/.manual.work/se2/mesh.npz")
        self.accumulator = MeshAccumulator()
        self.lock = threading.Lock()

        mesh_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(
            Mesh, str(self.get_parameter("mesh_topic").value), self.receive_mesh, mesh_qos)
        self.create_subscription(
            PoseStamped, str(self.get_parameter("pose_topic").value), self.receive_pose, 100)
        self.create_service(Trigger, "/m20_nav/save_se2_mesh", self.save)
        self.create_timer(5.0, self.report)
        self.get_logger().info(
            f"recording incremental Mesh to {self.get_parameter('output_path').value}; "
            "call /m20_nav/save_se2_mesh before stopping the mapping launch")

    def receive_mesh(self, message):
        try:
            with self.lock:
                self.accumulator.update_mesh(message)
        except ValueError as error:
            self.get_logger().error(f"rejecting Mesh update: {error}")

    def receive_pose(self, message):
        with self.lock:
            self.accumulator.update_pose(message)

    def save(self, _request, response):
        try:
            with self.lock:
                arrays = self.accumulator.snapshot()
                counters = (
                    len(self.accumulator.blocks), len(self.accumulator.trajectory),
                    self.accumulator.mesh_messages)
            path = save_npz_atomic(self.get_parameter("output_path").value, arrays)
            triangles = sum(
                len(arrays[f"t{number}"]) for number in range(counters[0]))
            response.success = True
            response.message = (
                f"saved {path}: {counters[0]} blocks, {triangles} triangles, "
                f"{counters[1]} poses from {counters[2]} Mesh messages")
            self.get_logger().info(response.message)
        except Exception as error:
            response.success = False
            response.message = str(error)
            self.get_logger().error(f"SE(2) mesh save failed: {error}")
        return response

    def report(self):
        with self.lock:
            blocks = len(self.accumulator.blocks)
            triangles = sum(len(value[1]) for value in self.accumulator.blocks.values())
            poses = len(self.accumulator.trajectory)
            messages = self.accumulator.mesh_messages
        self.get_logger().info(
            f"SE2_MAP_STATUS blocks={blocks} triangles={triangles} "
            f"poses={poses} mesh_messages={messages}")


def main(args=None):
    rclpy.init(args=args)
    node = Se2MeshRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
