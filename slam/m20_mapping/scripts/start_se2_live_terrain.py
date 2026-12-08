#!/usr/bin/env python3
"""Start the source SE(2) realtime classifier from the selected checkout."""

import argparse
import os
from pathlib import Path
import sys


def main():
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--source", type=Path, required=True)
    args, ros_args = parser.parse_known_args()

    source = args.source.expanduser().resolve()
    local_window = source / "terrain_variants" / "local_window"
    entrypoint = local_window / "realtime_node.py"
    if not entrypoint.is_file():
        raise SystemExit(f"SE(2) realtime classifier not found: {entrypoint}")

    sys.path.insert(0, str(source / "global_planner"))
    sys.path.insert(0, str(local_window))
    os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
    os.environ.setdefault("OMP_NUM_THREADS", "3")
    os.environ.setdefault("OMP_WAIT_POLICY", "PASSIVE")
    os.environ.setdefault("SE2_MAP_SESSION", "gazebo-live-map")

    # Leave only ROS arguments for rclpy's initializer in the source node.
    sys.argv = [sys.argv[0], *ros_args]
    from realtime_node import main as realtime_main
    realtime_main()


if __name__ == "__main__":
    main()
