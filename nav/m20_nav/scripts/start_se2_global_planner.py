#!/usr/bin/env python3
"""Validate a saved SE(2) map and replace this process with its global planner."""

import argparse
import importlib.util
import os
from pathlib import Path
import sys


def fail(message):
    raise SystemExit(f"m20_nav: {message}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--map", dest="map_directory", type=Path, required=True)
    parser.add_argument("--frame", default="map")
    parser.add_argument("--robot-start", action="store_true")
    parser.add_argument("--runtime", type=Path)
    args, ros_args = parser.parse_known_args()

    source = args.source.resolve()
    map_directory = args.map_directory.resolve()
    entrypoint = source / "global_planner" / "ros_node.py"
    if not entrypoint.is_file():
        fail(f"SE(2) planner entrypoint not found: {entrypoint}")
    missing = [name for name in ("navmesh.json", "field.npz")
               if not (map_directory / name).is_file()]
    if missing:
        fail(
            f"{map_directory} is a Lightning point-cloud map, not an SE(2) navigation map; "
            f"missing {', '.join(missing)}. Reconstruct nvblox mesh and run global_planner/build.py first.")
    for module in ("numpy", "scipy", "shapely", "yaml"):
        if importlib.util.find_spec(module) is None:
            fail(f"Python dependency {module!r} is missing; use the SE(2) project's requirements-core.txt")
    native = source / "global_planner" / "astar.so"
    if not native.is_file():
        fail(f"native planner is missing: run bash {source / 'global_planner' / 'build_native.sh'}")

    command = [sys.executable, str(entrypoint), str(map_directory), "--frame", args.frame]
    if args.runtime is not None:
        command.extend(["--runtime", str(args.runtime.resolve())])
    if args.robot_start:
        command.append("--robot-start")
    command.extend(ros_args)
    os.execv(sys.executable, command)


if __name__ == "__main__":
    main()
