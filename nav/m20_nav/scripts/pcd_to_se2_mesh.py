#!/usr/bin/env python3
"""Convert a Lightning PCD map into the block mesh consumed by the SE(2) planner."""

import argparse
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

import numpy as np


def read_vtk_polydata(path):
    """Read the ASCII legacy POLYDATA emitted by pcl_gp3_surface."""
    with Path(path).open("r", encoding="ascii") as stream:
        for line in stream:
            fields = line.split()
            if fields and fields[0] == "POINTS":
                point_count = int(fields[1])
                break
        else:
            raise ValueError("VTK file has no POINTS section")

        values = []
        required = point_count * 3
        while len(values) < required:
            line = stream.readline()
            if not line:
                raise ValueError("truncated VTK POINTS section")
            values.extend(float(value) for value in line.split())
        if len(values) != required:
            raise ValueError("unexpected data in VTK POINTS section")
        vertices = np.asarray(values, dtype=np.float32).reshape(-1, 3)

        for line in stream:
            fields = line.split()
            if fields and fields[0] == "POLYGONS":
                polygon_count = int(fields[1])
                integer_count = int(fields[2])
                break
        else:
            raise ValueError("VTK file has no POLYGONS section")

        values = []
        while len(values) < integer_count:
            line = stream.readline()
            if not line:
                raise ValueError("truncated VTK POLYGONS section")
            values.extend(int(value) for value in line.split())
        if len(values) != integer_count:
            raise ValueError("unexpected data in VTK POLYGONS section")

    triangles = []
    offset = 0
    for _ in range(polygon_count):
        size = values[offset]
        polygon = values[offset + 1:offset + 1 + size]
        offset += size + 1
        if size < 3:
            continue
        for index in range(1, size - 1):
            triangles.append((polygon[0], polygon[index], polygon[index + 1]))
    if offset != integer_count:
        raise ValueError("invalid VTK polygon sizes")
    triangles = np.asarray(triangles, dtype=np.int64).reshape(-1, 3)
    if len(triangles) and (triangles.min() < 0 or triangles.max() >= len(vertices)):
        raise ValueError("VTK triangle index is out of range")
    return vertices, triangles


def clean_triangles(vertices, triangles, max_edge_m):
    if not np.isfinite(vertices).all():
        raise ValueError("mesh contains non-finite vertices")
    xyz = vertices[triangles]
    edges = np.stack(
        (xyz[:, 1] - xyz[:, 0], xyz[:, 2] - xyz[:, 1], xyz[:, 0] - xyz[:, 2]),
        axis=1,
    )
    max_edges = np.linalg.norm(edges, axis=2).max(axis=1)
    normals = np.cross(xyz[:, 1] - xyz[:, 0], xyz[:, 2] - xyz[:, 0])
    area_twice = np.linalg.norm(normals, axis=1)
    keep = (area_twice > 1e-8) & (max_edges <= max_edge_m)
    cleaned = triangles[keep].copy()

    # The SE(2) heightfield treats only upward faces as support. GP3 inherits
    # normals oriented toward one PCD viewpoint, which reverses upper floors.
    # Winding every nonvertical face upward preserves walls as obstacles while
    # making observed floor and stair treads usable at every building level.
    kept_normals = normals[keep]
    reverse = kept_normals[:, 2] < 0.0
    cleaned[reverse, 1], cleaned[reverse, 2] = (
        cleaned[reverse, 2].copy(), cleaned[reverse, 1].copy())
    return cleaned, int((~keep).sum()), int(reverse.sum())


def block_arrays(vertices, triangles, block_size_m):
    centroids = vertices[triangles].mean(axis=1)
    block_keys = np.floor(centroids / block_size_m).astype(np.int32)
    groups = {}
    for triangle, raw_key in zip(triangles, block_keys):
        key = tuple(int(value) for value in raw_key)
        groups.setdefault(key, []).append(triangle)

    arrays = {
        "keys": np.asarray(sorted(groups), dtype=np.int32).reshape(-1, 3),
        "trajectory": np.empty((0, 8), dtype=np.float64),
        "block_size_m": np.asarray(block_size_m, dtype=np.float32),
        "frame": np.asarray("map"),
    }
    for number, key in enumerate(sorted(groups)):
        global_triangles = np.asarray(groups[key], dtype=np.int64).reshape(-1, 3)
        used, inverse = np.unique(global_triangles.reshape(-1), return_inverse=True)
        arrays[f"v{number}"] = vertices[used].astype(np.float32, copy=False)
        arrays[f"t{number}"] = inverse.reshape(-1, 3).astype(np.int32, copy=False)
    return arrays


def save_atomic(path, arrays):
    path = Path(path).expanduser().resolve()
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


def convert(input_path, output_path, normal_radius, triangle_radius, mu,
            max_edge_m, block_size_m):
    for executable in ("pcl_normal_estimation", "pcl_gp3_surface"):
        if shutil.which(executable) is None:
            raise RuntimeError(f"required PCL tool is missing: {executable}")
    input_path = Path(input_path).expanduser().resolve()
    if not input_path.is_file():
        raise FileNotFoundError(input_path)

    with tempfile.TemporaryDirectory(prefix="m20_pcd_mesh_") as directory:
        directory = Path(directory)
        normals = directory / "normals.pcd"
        vtk = directory / "mesh.vtk"
        subprocess.run([
            "pcl_normal_estimation", str(input_path), str(normals),
            "-radius", str(normal_radius),
        ], check=True)
        subprocess.run([
            "pcl_gp3_surface", str(normals), str(vtk),
            "-radius", str(triangle_radius), "-mu", str(mu),
        ], check=True)
        vertices, triangles = read_vtk_polydata(vtk)

    original_count = len(triangles)
    triangles, rejected, reversed_count = clean_triangles(
        vertices, triangles, max_edge_m)
    if not len(triangles):
        raise ValueError("surface reconstruction produced no usable triangles")
    arrays = block_arrays(vertices, triangles, block_size_m)
    arrays["source_pcd"] = np.asarray(str(input_path))
    arrays["normal_radius_m"] = np.asarray(normal_radius, dtype=np.float32)
    arrays["triangle_radius_m"] = np.asarray(triangle_radius, dtype=np.float32)
    arrays["max_edge_m"] = np.asarray(max_edge_m, dtype=np.float32)
    save_atomic(output_path, arrays)
    print(
        f"saved {Path(output_path).resolve()}: {len(arrays['keys'])} blocks, "
        f"{len(vertices)} vertices, {len(triangles)}/{original_count} triangles "
        f"({rejected} rejected, {reversed_count} rewound), "
        f"bounds={vertices.min(axis=0).tolist()}..{vertices.max(axis=0).tolist()}",
        flush=True,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--normal-radius", type=float, default=0.15)
    parser.add_argument("--triangle-radius", type=float, default=0.20)
    parser.add_argument("--mu", type=float, default=2.5)
    parser.add_argument("--max-edge", type=float, default=0.25)
    parser.add_argument("--block-size", type=float, default=1.2)
    args = parser.parse_args()
    positive = (args.normal_radius, args.triangle_radius, args.mu,
                args.max_edge, args.block_size)
    if not all(np.isfinite(value) and value > 0 for value in positive):
        parser.error("all reconstruction dimensions and mu must be positive and finite")
    convert(args.input, args.output, args.normal_radius, args.triangle_radius,
            args.mu, args.max_edge, args.block_size)


if __name__ == "__main__":
    main()
