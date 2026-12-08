#!/usr/bin/env python3
"""Reconstruct conservative dense surfaces from a sparse Lightning PCD map.

The output is a navigation candidate.  It never modifies the Lightning map.
Both a conservative ball-pivoting mesh and a smooth Poisson mesh can be
generated; the latter is filtered by input support distance and vertex density
to reduce invented surfaces across unobserved openings.
"""

import argparse
import json
import math
from pathlib import Path
import sys
import time

import numpy as np

from pcd_to_se2_mesh import block_arrays, clean_triangles, save_atomic


def positive_finite(value, name):
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be positive and finite")
    return value


def prepare_output(path):
    path = Path(path).expanduser().resolve()
    if path.exists() and any(path.iterdir()):
        raise FileExistsError(
            f"output directory is not empty: {path}; choose a new candidate directory")
    path.mkdir(parents=True, exist_ok=True)
    return path


def supported_vertex_mask(distances, densities, max_distance, density_quantile):
    distances = np.asarray(distances, dtype=np.float64)
    if distances.ndim != 1 or not np.isfinite(distances).all():
        raise ValueError("support distances must be a finite vector")
    keep = distances <= max_distance
    density_threshold = None
    if densities is not None:
        densities = np.asarray(densities, dtype=np.float64)
        if densities.shape != distances.shape or not np.isfinite(densities).all():
            raise ValueError("densities must match support distances")
        density_threshold = float(np.quantile(densities, density_quantile))
        keep &= densities >= density_threshold
    return keep, density_threshold


def height_colors(points):
    """Return a visible blue-green-orange height ramp for preview artifacts."""
    points = np.asarray(points, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
        raise ValueError("preview points must be a finite Nx3 array")
    if not len(points):
        return np.empty((0, 3), dtype=np.float64)
    low, high = np.quantile(points[:, 2], (0.01, 0.99))
    span = max(float(high - low), 1e-9)
    height = np.clip((points[:, 2] - low) / span, 0.0, 1.0)
    colors = np.empty((len(points), 3), dtype=np.float64)
    lower = height <= 0.5
    blend = height[lower] * 2.0
    colors[lower] = (
        np.asarray([0.08, 0.35, 0.95]) * (1.0 - blend[:, None])
        + np.asarray([0.10, 0.85, 0.35]) * blend[:, None])
    blend = (height[~lower] - 0.5) * 2.0
    colors[~lower] = (
        np.asarray([0.10, 0.85, 0.35]) * (1.0 - blend[:, None])
        + np.asarray([1.00, 0.35, 0.05]) * blend[:, None])
    return colors


def mesh_to_arrays(mesh, max_edge_m, block_size_m, source_pcd, method, metadata):
    vertices = np.asarray(mesh.vertices, dtype=np.float32)
    triangles = np.asarray(mesh.triangles, dtype=np.int64)
    original_count = len(triangles)
    triangles, rejected, rewound = clean_triangles(
        vertices, triangles, max_edge_m=max_edge_m)
    if not len(triangles):
        raise ValueError(f"{method} reconstruction produced no usable triangles")
    arrays = block_arrays(vertices, triangles, block_size_m)
    arrays.update({
        "source_pcd": np.asarray(str(source_pcd)),
        "reconstruction": np.asarray(f"open3d_{method}"),
        "max_edge_m": np.asarray(max_edge_m, dtype=np.float32),
    })
    for key, value in metadata.items():
        if isinstance(value, (int, float, str, bool)):
            arrays[key] = np.asarray(value)
    stats = {
        "vertices": int(len(vertices)),
        "triangles_before_edge_filter": int(original_count),
        "triangles": int(len(triangles)),
        "triangles_rejected": int(rejected),
        "triangles_rewound": int(rewound),
        "blocks": int(len(arrays["keys"])),
        "bounds_min": vertices.min(axis=0).astype(float).tolist(),
        "bounds_max": vertices.max(axis=0).astype(float).tolist(),
    }
    return arrays, stats


def write_candidate(o3d, mesh, output, input_cloud, method, args, metadata):
    output.mkdir(parents=True, exist_ok=False)
    mesh.remove_degenerate_triangles()
    mesh.remove_duplicated_triangles()
    mesh.remove_duplicated_vertices()
    mesh.remove_unreferenced_vertices()
    mesh.compute_vertex_normals()
    mesh.vertex_colors = o3d.utility.Vector3dVector(
        height_colors(np.asarray(mesh.vertices)))

    arrays, stats = mesh_to_arrays(
        mesh, args.max_edge, args.block_size, args.input, method, metadata)
    save_atomic(output / "mesh.npz", arrays)
    if not o3d.io.write_triangle_mesh(str(output / "surface.ply"), mesh):
        raise IOError(f"failed to write {output / 'surface.ply'}")

    sample_count = max(len(input_cloud.points), args.dense_points)
    dense = mesh.sample_points_uniformly(number_of_points=sample_count)
    if not o3d.io.write_point_cloud(
            str(output / "dense_surface.pcd"), dense, write_ascii=False,
            compressed=True, print_progress=False):
        raise IOError(f"failed to write {output / 'dense_surface.pcd'}")
    stats.update(metadata)
    stats["dense_surface_points"] = int(len(dense.points))
    (output / "reconstruction.json").write_text(
        json.dumps(stats, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(
        f"{method}: {stats['vertices']} vertices, {stats['triangles']} triangles, "
        f"{stats['blocks']} blocks -> {output}", flush=True)
    return stats


def reconstruct(args):
    try:
        import open3d as o3d
    except ImportError as error:
        raise RuntimeError(
            "Open3D could not be imported. Run this script with the compatible "
            ".venv_recon Python environment.") from error

    args.input = Path(args.input).expanduser().resolve()
    if not args.input.is_file():
        raise FileNotFoundError(args.input)
    output = prepare_output(args.output)
    started = time.monotonic()
    cloud = o3d.io.read_point_cloud(
        str(args.input), remove_nan_points=True, remove_infinite_points=True)
    if len(cloud.points) < 100:
        raise ValueError("input point cloud is empty or too small")

    nearest = np.asarray(cloud.compute_nearest_neighbor_distance())
    nearest = nearest[np.isfinite(nearest) & (nearest > 0)]
    if not len(nearest):
        raise ValueError("input point cloud has no finite point spacing")
    spacing = {
        "nearest_q25_m": float(np.quantile(nearest, 0.25)),
        "nearest_q50_m": float(np.quantile(nearest, 0.50)),
        "nearest_q75_m": float(np.quantile(nearest, 0.75)),
        "input_points": int(len(cloud.points)),
    }
    normal_radius = args.normal_radius or max(0.20, 3.0 * spacing["nearest_q50_m"])
    cloud.estimate_normals(
        o3d.geometry.KDTreeSearchParamHybrid(radius=normal_radius, max_nn=60))
    cloud.orient_normals_consistent_tangent_plane(args.normal_neighbors)
    cloud.normalize_normals()

    results = {}
    if args.method in ("bpa", "both"):
        base = spacing["nearest_q50_m"]
        radii = [base * scale for scale in args.bpa_scales]
        mesh = o3d.geometry.TriangleMesh.create_from_point_cloud_ball_pivoting(
            cloud, o3d.utility.DoubleVector(radii))
        metadata = dict(spacing)
        metadata.update({
            "normal_radius_m": normal_radius,
            "bpa_radii_m": radii,
        })
        results["bpa"] = write_candidate(
            o3d, mesh, output / "bpa", cloud, "bpa", args, metadata)

    if args.method in ("poisson", "both"):
        mesh, densities = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(
            cloud, depth=args.poisson_depth, scale=args.poisson_scale,
            linear_fit=False, n_threads=args.threads)
        # Poisson is watertight and extrapolates.  Retain only vertices close to
        # observed input and with sufficient reconstruction density.
        vertices_as_cloud = o3d.geometry.PointCloud(mesh.vertices)
        support_distance = np.asarray(
            vertices_as_cloud.compute_point_cloud_distance(cloud))
        keep, density_threshold = supported_vertex_mask(
            support_distance, np.asarray(densities), args.support_distance,
            args.density_quantile)
        mesh.remove_vertices_by_mask(~keep)
        metadata = dict(spacing)
        metadata.update({
            "normal_radius_m": normal_radius,
            "poisson_depth": args.poisson_depth,
            "poisson_scale": args.poisson_scale,
            "support_distance_m": args.support_distance,
            "density_quantile": args.density_quantile,
            "density_threshold": density_threshold,
            "vertices_removed_as_unsupported": int((~keep).sum()),
        })
        results["poisson"] = write_candidate(
            o3d, mesh, output / "poisson", cloud, "poisson", args, metadata)

    summary = {
        "source_pcd": str(args.input),
        "output": str(output),
        "elapsed_seconds": time.monotonic() - started,
        "candidates": results,
    }
    (output / "summary.json").write_text(
        json.dumps(summary, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(f"completed in {summary['elapsed_seconds']:.2f}s -> {output}", flush=True)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="Lightning global.pcd")
    parser.add_argument("output", type=Path, help="new candidate output directory")
    parser.add_argument("--method", choices=("bpa", "poisson", "both"), default="both")
    parser.add_argument("--normal-radius", type=float, default=None)
    parser.add_argument("--normal-neighbors", type=int, default=30)
    parser.add_argument("--bpa-scales", type=float, nargs="+", default=(1.0, 2.0, 4.0))
    parser.add_argument("--poisson-depth", type=int, default=9)
    parser.add_argument("--poisson-scale", type=float, default=1.05)
    parser.add_argument("--density-quantile", type=float, default=0.02)
    parser.add_argument("--support-distance", type=float, default=0.25)
    parser.add_argument("--max-edge", type=float, default=0.30)
    parser.add_argument("--block-size", type=float, default=1.2)
    parser.add_argument("--dense-points", type=int, default=300000)
    parser.add_argument("--threads", type=int, default=-1)
    args = parser.parse_args(argv)
    for value, name in (
        (args.poisson_scale, "poisson scale"),
        (args.support_distance, "support distance"),
        (args.max_edge, "maximum edge"),
        (args.block_size, "block size"),
    ):
        positive_finite(value, name)
    if args.normal_radius is not None:
        positive_finite(args.normal_radius, "normal radius")
    if not args.bpa_scales or not all(
            math.isfinite(value) and value > 0 for value in args.bpa_scales):
        parser.error("BPA scales must be positive and finite")
    if not 0 <= args.density_quantile < 1:
        parser.error("density quantile must be in [0, 1)")
    if args.normal_neighbors < 3 or args.poisson_depth < 2:
        parser.error("normal neighbors and Poisson depth are too small")
    if args.dense_points < 1 or args.threads == 0 or args.threads < -1:
        parser.error("dense points/threads are invalid")
    return args


def main():
    try:
        reconstruct(parse_args())
    except Exception as error:
        print(f"error: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
