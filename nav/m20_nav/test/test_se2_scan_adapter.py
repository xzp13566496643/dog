"""Route geometry contract between ASA and SCAN."""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from se2_mppi_adapter import route_data
from se2_scan_adapter import flat_path


def route(poses, modes=None):
    data = {"schema": 1, "frame_id": "map", "stamp": [1, 2], "poses": poses,
            "modes": modes if modes is not None else [
                {"terrain": "flat", "start_m": 0, "end_m": 1}]}
    return route_data(data, "map")[1]


class TestScanRoute(unittest.TestCase):
    def test_flat_deduplicates_pivots_and_keeps_final_height(self):
        segments = route([[0, 0, -.31, 0], [0, 0, -.31, 1],
                          [.5, 0, -.25, 1], [.99, 0, -.30, 1], [1, 0, -.32, 2]])
        path = flat_path(segments, "map")
        self.assertEqual(path.header.frame_id, "map")
        self.assertEqual([p.pose.position.x for p in path.poses], [0., .5, 1.])
        self.assertEqual(path.poses[-1].pose.position.z, -.32)

    def test_consecutive_flat_segments_not_truncated(self):
        segments = route([[0, 0, 0, 0], [.5, 0, 0, 0], [1, 0, 0, 0]], [
            {"terrain": "flat", "start_m": 0, "end_m": .5},
            {"terrain": "flat", "start_m": .5, "end_m": 1}])
        self.assertEqual(len(flat_path(segments, "map").poses), 3)

    def test_stair_and_pivot_only_are_not_sent(self):
        segments = route([[0, 0, 0, 0], [1, 0, .4, 0]], [
            {"terrain": "stair_up", "start_m": 0, "end_m": 1}])
        with self.assertRaisesRegex(ValueError, "stairs_unsupported"):
            flat_path(segments, "map")
        pivot = route([[0, 0, 0, 0], [0, 0, 0, 1]], [
            {"terrain": "flat", "start_m": 0, "end_m": 0}])
        with self.assertRaisesRegex(ValueError, "empty_translation"):
            flat_path(pivot, "map")
        self.assertFalse(flat_path((), "map").poses)


if __name__ == "__main__":
    unittest.main()
