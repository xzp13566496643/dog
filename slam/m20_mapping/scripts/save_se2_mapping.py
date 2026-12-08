#!/usr/bin/env python3
"""Save one live mapping session and build its static SE(2) map."""

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_directory

import rclpy
from lightning.srv import SaveMap
from rcl_interfaces.srv import GetParameters
from std_srvs.srv import Trigger


def call(node, service_type, name, request):
    client = node.create_client(service_type, name)
    if not client.wait_for_service(timeout_sec=5):
        raise RuntimeError(f"{name} unavailable; keep the mapping launch running")
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=120)
    if not future.done():
        raise RuntimeError(f"{name} timed out; check the mapping logs before retrying")
    return future.result()


def save_and_build(args, node):
    get = GetParameters.Request(names=["output_path"])
    values = call(node, GetParameters, "/se2_mesh_recorder/get_parameters", get).values
    if len(values) != 1 or not values[0].string_value:
        raise RuntimeError("Mesh recorder did not report an output path")
    mesh = Path(values[0].string_value).resolve()
    stage = mesh.parent.parent
    if mesh.name != "mesh.npz" or mesh.parent.name != "se2" or not stage.name.endswith(".work"):
        raise RuntimeError("Use the m20_bringup mapping launch to create a map bundle")
    map_id = stage.name.removesuffix(".work").removeprefix(".")
    if args.map_id and args.map_id != map_id:
        raise RuntimeError(f"Current mapping session is {map_id}, not {args.map_id}")
    target = stage.parent / map_id
    if target.exists():
        raise RuntimeError(f"Map already exists: {target}")
    lock = stage / "saving"
    lock.mkdir(exist_ok=False)
    try:
        build_bundle(args, node, mesh, stage, map_id, target)
    finally:
        lock.rmdir()


def build_bundle(args, node, mesh, stage, map_id, target):
    lightning_map = stage / "lightning_work" / "data" / map_id
    if lightning_map.exists() and any(lightning_map.iterdir()):
        raise RuntimeError(f"Previous save is incomplete at {stage}; keep it and start a new map ID")
    for path in (mesh, mesh.parent / "field.npz", mesh.parent / "navmesh.json"):
        if path.exists():
            raise RuntimeError(f"Output already exists: {path}; start a new mapping session")

    source = args.se2_source.resolve()
    builder = source / "global_planner/build.py"
    if not builder.is_file():
        raise RuntimeError(f"SE(2) builder not found: {builder}")
    result = call(node, Trigger, "/m20_nav/save_se2_mesh", Trigger.Request())
    if not result.success or not mesh.is_file():
        raise RuntimeError(f"Mesh save failed: {result.message}")
    print(result.message, flush=True)

    result = call(node, SaveMap, "/lightning/save_map", SaveMap.Request(map_id=map_id))
    if result.response != 0 or not (lightning_map / "global.pcd").is_file():
        raise RuntimeError(f"Lightning save not verified at {lightning_map} (status {result.response})")
    print(f"Lightning map saved: {lightning_map}", flush=True)

    env = dict(os.environ)
    env["PYTHONPATH"] = os.pathsep.join(filter(None, [
        str(source / "terrain_variants/local_window"),
        str(source / "global_planner"), env.get("PYTHONPATH", ""),
    ]))
    with TemporaryDirectory(prefix=".se2-build-", dir=mesh.parent) as staging:
        subprocess.run([sys.executable, str(builder), str(mesh), "--output", staging],
                       cwd=source, env=env, check=True)
        field, graph = (Path(staging) / name for name in ("field.npz", "navmesh.json"))
        document = json.loads(graph.read_text())
        if not field.is_file() or not document["metrics"]["traversable_spans"]:
            raise RuntimeError("SE(2) build found no traversable surfaces")
        # Publish the graph last. It is the planner's entry point.
        for product in (field, graph):
            os.link(product, mesh.parent / product.name)
    if not (lightning_map / "index.txt").is_file():
        raise RuntimeError("Lightning localization index is missing")
    bundle = stage / "bundle"
    bundle.mkdir()
    lightning_map.rename(bundle / "lightning")
    mesh.parent.rename(bundle / "se2")
    (bundle / "manifest.json").write_text(json.dumps({
        "map_id": map_id, "lightning": "lightning", "se2": "se2",
        "nav_frame": "map",
    }, indent=2) + "\n")
    if target.exists():
        raise RuntimeError(f"Map already exists: {target}")
    bundle.rename(target)
    print(f"Map bundle saved: {target}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map-id", help="Optional check against the active map ID")
    parser.add_argument("--se2-source", type=Path,
                        default=Path(get_package_share_directory("m20_asa")))
    args = parser.parse_args()
    if args.map_id is not None and (args.map_id in ("", ".", "..") or "/" in args.map_id or "\\" in args.map_id):
        parser.error("--map-id must be a directory name, not a path")
    rclpy.init(args=[])
    node = rclpy.create_node("m20_save_se2_mapping")
    try:
        save_and_build(args, node)
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as error:
        print(f"Map bundle incomplete: {error}", file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
