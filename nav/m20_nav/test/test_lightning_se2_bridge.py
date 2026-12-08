import importlib.util
import math
from pathlib import Path
import unittest


MODULE = Path(__file__).parents[1] / "scripts" / "lightning_se2_bridge.py"
SPEC = importlib.util.spec_from_file_location("lightning_se2_bridge", MODULE)
bridge = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(bridge)

CLOUD_MODULE = Path(__file__).parents[1] / "scripts" / "se2_cloud_bridge.py"
CLOUD_SPEC = importlib.util.spec_from_file_location("se2_cloud_bridge", CLOUD_MODULE)
cloud_bridge = importlib.util.module_from_spec(CLOUD_SPEC)
CLOUD_SPEC.loader.exec_module(cloud_bridge)


class BridgeMathTest(unittest.TestCase):
    def assert_vector_close(self, actual, expected, tolerance=1e-9):
        self.assertEqual(len(actual), len(expected))
        for value, target in zip(actual, expected):
            self.assertAlmostEqual(value, target, delta=tolerance)

    def test_normalize_rejects_zero_quaternion(self):
        with self.assertRaises(ValueError):
            bridge.normalize_quaternion((0.0, 0.0, 0.0, 0.0))

    def test_world_velocity_is_rotated_into_body_frame(self):
        yaw_90 = (0.0, 0.0, math.sin(math.pi / 4.0), math.cos(math.pi / 4.0))
        linear, angular = bridge.body_twist(
            (0.0, 0.0, 0.0), yaw_90, (0.0, 1.0, 0.0), yaw_90, 1.0)
        self.assert_vector_close(linear, (1.0, 0.0, 0.0))
        self.assert_vector_close(angular, (0.0, 0.0, 0.0))

    def test_yaw_rate_uses_relative_quaternion(self):
        identity = (0.0, 0.0, 0.0, 1.0)
        yaw_90 = (0.0, 0.0, math.sin(math.pi / 4.0), math.cos(math.pi / 4.0))
        linear, angular = bridge.body_twist(
            (0.0, 0.0, 0.0), identity, (0.0, 0.0, 0.0), yaw_90, 0.5)
        self.assert_vector_close(linear, (0.0, 0.0, 0.0))
        self.assert_vector_close(angular, (0.0, 0.0, math.pi))

    def test_sensor_translation_is_rotated_into_world_frame(self):
        yaw_90 = (0.0, 0.0, math.sin(math.pi / 4.0), math.cos(math.pi / 4.0))
        self.assert_vector_close(
            bridge.sensor_position((1.0, 2.0, 3.0), yaw_90, (0.3, 0.0, -0.1)),
            (1.0, 2.3, 2.9),
        )

    def test_cloud_translation_and_non_finite_rejection(self):
        self.assert_vector_close(
            cloud_bridge.translate_point(
                (1.0, 2.0, 3.0, 4.0), (0.3, -0.2, 0.1)),
            (1.3, 1.8, 3.1, 4.0),
        )
        self.assertIsNone(cloud_bridge.translate_point(
            (float("nan"), 2.0, 3.0, 4.0), (0.3, -0.2, 0.1)))


if __name__ == "__main__":
    unittest.main()
