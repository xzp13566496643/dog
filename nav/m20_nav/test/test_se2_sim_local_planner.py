import unittest
from pathlib import Path
from runpy import run_path

import numpy as np
import rclpy


M = run_path(str(Path(__file__).resolve().parents[1] / "scripts/se2_sim_local_planner.py"))


class LocalPlannerTest(unittest.TestCase):
    def test_timer_uses_default_and_explicit_rate(self):
        for args, expected_ns in (([], 50_000_000),
                                  (["--ros-args", "-p", "planner_rate_hz:=10.0"], 100_000_000)):
            rclpy.init(args=args)
            node = None
            try:
                node = M["LocalPlanner"]()
                self.assertEqual(next(iter(node.timers)).timer_period_ns, expected_ns)
            finally:
                if node is not None:
                    node.destroy_node()
                rclpy.shutdown()

    def test_clear_goal_can_advance(self):
        v, w, _ = M["select_arc"](np.empty((0, 2)), [.45, 0.], .15)
        self.assertGreater(v, 0.)
        self.assertAlmostEqual(w, 0.)

    def test_wall_blocks_all_forward_candidates(self):
        wall = np.column_stack((np.full(41, .50), np.linspace(-.6, .6, 41)))
        self.assertIsNone(M["select_arc"](wall, [.45, 0.], .15))

    def test_obstacle_outside_sweep_does_not_block(self):
        v, _, _ = M["select_arc"](np.array([[.45, .62]]), [.45, 0.], .15)
        self.assertGreater(v, 0.)

    def test_stationary_turn_checks_swept_footprint(self):
        points = np.array([[.36, .36]])
        self.assertTrue(M["clear"](M["rollout"](0., 0.), points))
        self.assertFalse(M["clear"](M["rollout"](0., .45), points))


if __name__ == "__main__":
    unittest.main()
