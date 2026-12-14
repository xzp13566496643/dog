from pathlib import Path
import json
import math
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from rclpy.clock import Clock
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from se2_mppi_adapter import (
    FlatController, MppiAdapter, StairController, obstacle_points, resample_path, route_data,
)


class MppiAdapterTest(unittest.TestCase):
    def setUp(self):
        self.route = {"schema": 1, "frame_id": "map", "stamp": [12, 3],
                      "poses": [[0., 0., -.3, 0.], [1., 0., -.32, .1]],
                      "modes": [{"terrain": "flat", "start_m": 0., "end_m": 1.}]}
        self.mixed = {**self.route,
                      "poses": [[0., 0., 0., 0.], [1., 0., 0., 0.],
                                [2., 0., .6, .3], [3., 0., .6, .3]],
                      "modes": [{"terrain": "flat", "start_m": 0., "end_m": 1.2},
                                {"terrain": "stair_up", "start_m": 1.2, "end_m": 2., "Gait": 12291},
                                {"terrain": "flat", "start_m": 2., "end_m": 3.}]}

    def test_route_geometry_and_cancel(self):
        stamp, segments = route_data(self.route, "map")
        self.assertEqual(stamp, (12, 3))
        np.testing.assert_array_equal(segments[0].poses, self.route["poses"])
        self.assertEqual(route_data({**self.route, "poses": [], "modes": []}, "map")[1], ())

    def test_complete_route_is_accepted_and_split_at_xy_distance(self):
        _, segments = route_data(self.mixed, "map")
        self.assertEqual([s.terrain for s in segments], ["flat", "stair_up", "flat"])
        self.assertEqual(segments[1].mode["Gait"], 12291)
        np.testing.assert_allclose(segments[0].poses[-1], [1.2, 0., .12, .06])
        np.testing.assert_array_equal(segments[0].poses[-1], segments[1].poses[0])
        np.testing.assert_array_equal(segments[1].poses[-1], segments[2].poses[0])

    def test_wrong_frame_gap_and_incomplete_coverage_are_rejected(self):
        with self.assertRaisesRegex(ValueError, "frame"):
            route_data(self.route, "odom")
        with self.assertRaisesRegex(ValueError, "gaps"):
            route_data({**self.mixed, "modes": self.mixed["modes"][1:]}, "map")
        with self.assertRaisesRegex(ValueError, "cover"):
            route_data({**self.mixed, "modes": self.mixed["modes"][:-1]}, "map")

    def test_boundary_turn_and_zero_distance_route_are_retained(self):
        route = {**self.route,
                 "poses": [[0., 0., 0., 0.], [1., 0., 0., 0.],
                           [1., 0., 0., .5], [1., 1., -.5, .5]],
                 "modes": [{"terrain": "flat", "start_m": 0., "end_m": 1.},
                           {"terrain": "stair_down", "start_m": 1., "end_m": 2.}]}
        _, segments = route_data(route, "map")
        np.testing.assert_array_equal(segments[0].poses, route["poses"][:3])
        np.testing.assert_array_equal(segments[1].poses, route["poses"][2:])
        zero = {**route, "poses": route["poses"][1:3],
                "modes": [{"terrain": "flat", "start_m": 0., "end_m": 0.}]}
        np.testing.assert_array_equal(route_data(zero, "map")[1][0].poses, zero["poses"])

    def adapter(self):
        follow = Mock()
        follow.server_is_ready.return_value = True
        flat = FlatController(follow)
        stair = StairController(follow)
        node = SimpleNamespace(frame="map", route_stamp=None, generation=0, segments=(),
                               segment_index=0, goal_handle=None, handle_generation=None,
                               sending=False, cancelling=False, reason="no_path", command_at=-math.inf,
                               command=Twist(), odom_at=time.monotonic(), scan_at=time.monotonic(),
                               last_status=None, controllers={"flat": flat, "stair_up": stair,
                                                              "stair_down": stair},
                               output=Mock(), status=Mock(), get_clock=Clock,
                               get_logger=lambda: Mock())
        for name in ("invalidate", "receive_route", "send_goal", "goal_response", "goal_result",
                     "cancel_active", "receive_command", "tick"):
            setattr(node, name, getattr(MppiAdapter, name).__get__(node))
        return node, follow

    def start_segment(self, node, follow, interface, fallback):
        follow.send_goal_async.reset_mock()
        node.tick()
        follow.send_goal_async.assert_called_once()
        goal = follow.send_goal_async.call_args.args[0]
        status = json.loads(node.status.publish.call_args.args[0].data)
        self.assertEqual(status["control_interface"], interface)
        self.assertEqual(status["fallback"], fallback)
        self.assertEqual(goal.controller_id, "FollowPath")
        self.assertEqual(node.output.publish.call_args.args[0].twist.linear.x, 0.)
        handle = Mock(accepted=True)
        response = Mock()
        response.result.return_value = handle
        callback = follow.send_goal_async.return_value.add_done_callback.call_args.args[0]
        callback(response)
        return goal, handle

    def finish_segment(self, handle, status):
        callback = handle.get_result_async.return_value.add_done_callback.call_args.args[0]
        result = Mock()
        result.result.return_value.status = status
        callback(result)

    def test_dispatches_flat_stairs_flat_and_arrives_after_final_segment(self):
        node, follow = self.adapter()
        node.receive_route(String(data=json.dumps(self.mixed)))
        goals = []
        for i, (interface, fallback) in enumerate((("flat", False), ("stair", True), ("flat", False))):
            self.assertEqual(node.segment_index, i)
            goal, handle = self.start_segment(node, follow, interface, fallback)
            goals.append(goal)
            velocity = Twist()
            velocity.linear.x = .25
            node.receive_command(velocity)
            node.tick()
            self.assertEqual(node.output.publish.call_args.args[0].twist.linear.x, .25)
            self.finish_segment(handle, GoalStatus.STATUS_SUCCEEDED)
            self.assertEqual(node.reason == "arrived", i == 2)
        ends = [goal.path.poses[-1].pose.position for goal in goals]
        self.assertEqual([p.x for p in ends], [1.2, 2., 3.])
        self.assertEqual([p.z for p in ends[1:]], [.6, .6])

    def test_abort_stops_and_preempted_success_does_not_skip_replacement(self):
        node, follow = self.adapter()
        node.receive_route(String(data=json.dumps(self.mixed)))
        _, handle = self.start_segment(node, follow, "flat", False)
        self.finish_segment(handle, GoalStatus.STATUS_SUCCEEDED)
        _, handle = self.start_segment(node, follow, "stair", True)
        self.finish_segment(handle, GoalStatus.STATUS_ABORTED)
        self.assertEqual(node.reason, "mppi_aborted")
        self.assertFalse(node.segments)

        node.receive_route(String(data=json.dumps({**self.mixed, "stamp": [13, 0]})))
        _, handle = self.start_segment(node, follow, "flat", False)
        node.receive_route(String(data=json.dumps({**self.route, "stamp": [14, 0]})))
        handle.cancel_goal_async.assert_called_once()
        self.finish_segment(handle, GoalStatus.STATUS_SUCCEEDED)
        self.assertEqual(node.segment_index, 0)
        self.assertEqual(len(node.segments), 1)
        goal, _ = self.start_segment(node, follow, "flat", False)
        self.assertEqual(goal.path.poses[-1].pose.position.x, 1.)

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
