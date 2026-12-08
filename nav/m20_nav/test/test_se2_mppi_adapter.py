from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from se2_mppi_adapter import obstacle_points, resample_path, route_data


class MppiAdapterTest(unittest.TestCase):
    def setUp(self):
        self.route = {"schema": 1, "frame_id": "map", "stamp": [12, 3],
                      "poses": [[0., 0., -.3, 0.], [1., 0., -.32, .1]],
                      "modes": [{"terrain": "flat"}]}

    def test_route_geometry_and_cancel(self):
        stamp, poses = route_data(self.route, "map")
        self.assertEqual(stamp, (12, 3))
        np.testing.assert_array_equal(poses, self.route["poses"])
        self.assertIsNone(route_data({**self.route, "poses": [], "modes": []}, "map")[1])

    def test_stairs_and_wrong_frame_rejected(self):
        with self.assertRaisesRegex(ValueError, "flat"):
            route_data({**self.route, "modes": [{"terrain": "stair_up"}]}, "map")
        with self.assertRaisesRegex(ValueError, "frame"):
            route_data(self.route, "odom")

    def test_obstacle_height_filter_preserves_sensor_coordinates(self):
        points = np.array([[1., .2, -.25], [2., 0., -.63],
                           [1., 0., 1.], [0., np.nan, .1]], dtype=np.float32)
        np.testing.assert_array_equal(obstacle_points(points, -.013), points[:1])

    def test_resampling_keeps_corners_and_in_place_turn(self):
        route = np.array([[0., 0., -.3, 0.], [.21, 0., -.3, 0.],
                          [.21, 0., -.3, .4], [.21, .22, -.31, .4]])
        samples = resample_path(route)
        self.assertLessEqual(np.linalg.norm(np.diff(samples[:, :3], axis=0), axis=1).max(),
                             .05 + 1.e-9)
        for anchor in route:
            self.assertTrue(np.any(np.all(samples == anchor, axis=1)))
        before_turn = np.flatnonzero(np.all(samples == route[1], axis=1))[0]
        np.testing.assert_array_equal(samples[before_turn:before_turn + 2], route[1:3])

    def test_resampling_wraps_yaw_by_shortest_arc(self):
        route = np.array([[0., 0., 0., np.deg2rad(179.)], [.10, 0., 0., np.deg2rad(-179.)]])
        samples = resample_path(route)
        self.assertEqual(samples.shape, (3, 4))
        self.assertAlmostEqual(abs(samples[1, 3]), np.pi)
        np.testing.assert_array_equal(samples[[0, -1]], route)


if __name__ == "__main__":
    unittest.main()
