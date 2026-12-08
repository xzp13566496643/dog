#!/usr/bin/env python3
"""Record the real scores emitted by the opt-in Humble MPPI probe."""

import argparse
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import time
from zoneinfo import ZoneInfo

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


BASE = ("seq", "sim_ns", "iteration", "candidates", "failed", "best_index")
STATS = ("min", "mean", "max", "at_best", "nonfinite")


def flatten(doc, names, elapsed):
    row = {"elapsed_wall_s": round(elapsed, 6)}
    row.update((key, doc[key]) for key in BASE)
    for name in ("total", "control_term", *names):
        stats = doc[name] if name in ("total", "control_term") else doc["critics"][name]
        for key in STATS:
            row[f"{name}.{key}"] = None if stats is None else stats[key]
    return row


def fmt(value):
    return "--" if value is None else f"{value:.3g}"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default="/m20_nav/mppi_scores")
    parser.add_argument("--csv", type=Path)
    parser.add_argument("--rate", type=float, default=5.0, help="terminal display rate in Hz")
    parser.add_argument("--duration", type=float, help="optional wall-clock recording length in seconds")
    args = parser.parse_args()
    if not math.isfinite(args.rate) or args.rate <= 0:
        parser.error("--rate must be finite and positive")
    if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0):
        parser.error("--duration must be finite and positive")
    filename = args.csv
    if filename is None:
        date = datetime.now(ZoneInfo("Asia/Shanghai")).strftime("%Y%m%d_%H%M%S")
        filename = Path(__file__).resolve().parents[1] / "outputs" / f"mppi_scores_{date}.csv"
    filename.parent.mkdir(parents=True, exist_ok=True)
    rclpy.init(args=[])
    node = rclpy.create_node("record_mppi_scores")
    start = time.monotonic()
    writer, names, previous_seq = None, None, None
    count = skipped = restarts = bad = 0
    last_output = -math.inf
    try:
        with filename.open("x", newline="", buffering=1) as stream:
            def receive(msg):
                nonlocal writer, names, previous_seq, count, skipped, restarts, bad, last_output
                elapsed = time.monotonic() - start
                try:
                    doc = json.loads(msg.data)
                    if doc["version"] != 1:
                        raise ValueError("unsupported score data version")
                    current_names = tuple(sorted(doc["critics"]))
                    if names is not None and current_names != names:
                        raise ValueError("critic set changed; start a separate recording")
                    row = flatten(doc, current_names, elapsed)
                except (KeyError, ValueError, TypeError) as exc:
                    bad += 1
                    if bad == 1:
                        print(f"Skipped invalid score message: {exc}", flush=True)
                    return
                if writer is None:
                    names = current_names
                    writer = csv.DictWriter(stream, fieldnames=list(row))
                    writer.writeheader()
                seq = doc["seq"]
                if previous_seq is not None:
                    if seq <= previous_seq:
                        restarts += 1
                    elif seq > previous_seq + 1:
                        skipped += seq - previous_seq - 1
                previous_seq = seq
                writer.writerow(row)
                count += 1
                if elapsed - last_output >= 1.0 / args.rate:
                    last_output = elapsed
                    total = doc["total"]
                    costs = " ".join(f"{name}={fmt(stats['at_best']) if stats else '--'}"
                                     for name, stats in doc["critics"].items())
                    failed = " | ALL COLLIDE / RETRY" if doc["failed"] else ""
                    print(f"sim={doc['sim_ns'] * 1.e-9:7.2f}s | #{seq} | {doc['candidates']} candidates "
                          f"| total min/mean/max={fmt(total['min'])}/{fmt(total['mean'])}/{fmt(total['max'])}"
                          f" | best sample: {costs}{failed}", flush=True)

            node.create_subscription(String, args.topic, receive,
                                     QoSProfile(depth=256, reliability=ReliabilityPolicy.BEST_EFFORT))
            print(f"Waiting for {args.topic}; CSV: {filename}", flush=True)
            next_notice = start + 4.0
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)
                now = time.monotonic()
                if args.duration is not None and now - start >= args.duration:
                    break
                if count == 0 and now >= next_notice:
                    next_notice = now + 8.0
                    if node.count_publishers(args.topic):
                        print("Probe found. Send a valid navigation goal to start scoring.", flush=True)
                    else:
                        print("No scoring publisher yet. Check the test overlay and ROS_DOMAIN_ID.", flush=True)
    except FileExistsError:
        print(f"CSV already exists: {filename}")
        return 2
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print(f"Score batches: {count}; gaps: {skipped}; restarts: {restarts}; invalid: {bad}; CSV: {filename}")
    return 0 if count else 1


if __name__ == "__main__":
    raise SystemExit(main())
