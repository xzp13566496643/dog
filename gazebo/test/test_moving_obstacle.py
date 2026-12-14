import math
from pathlib import Path
import sys
import unittest
from xml.etree import ElementTree

from rosgraph_msgs.msg import Clock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from moving_obstacle import Path as ObstaclePath, SimulationClock, box_sdf, parse_args


class MovingObstacleTest(unittest.TestCase):
    def test_once_and_multi_segment_speed(self):
        path = ObstaclePath([(0., 0.), (3., 4.), (3., 6.)], "once")
        self.assertEqual(path.at(2.5), (1.5, 2.))
        self.assertEqual(path.at(5.), (3., 4.))
        self.assertEqual(path.at(6.), (3., 5.))
        self.assertEqual(path.at(20.), (3., 6.))

    def test_pingpong_and_loop_do_not_jump(self):
        path = ObstaclePath([(0., 0.), (3., 0.), (3., 4.)], "pingpong")
        self.assertEqual(path.at(7.), (3., 4.))
        self.assertEqual(path.at(9.), (3., 2.))
        self.assertEqual(path.at(14.), (0., 0.))
        loop = ObstaclePath([(0., 0.), (3., 0.), (3., 4.)], "loop")
        self.assertEqual(loop.at(9.5), (1.5, 2.))
        self.assertEqual(loop.at(12.), (0., 0.))

    def test_collision_and_visual_match(self):
        model = ElementTree.fromstring(box_sdf("moving_box", (.6, .6, .9))).find("model")
        link = model.find("link")
        self.assertEqual(model.get("name"), "moving_box")
        self.assertEqual(link.findtext("kinematic"), "true")
        self.assertEqual(link.findtext("collision/geometry/box/size"), "0.6 0.6 0.9")
        self.assertEqual(link.findtext("collision/geometry/box/size"), link.findtext("visual/geometry/box/size"))

    def test_sim_clock_pauses_and_never_jumps_backwards(self):
        clock = SimulationClock()
        for seconds in (10, 11, 11, 2, 3):
            msg = Clock()
            msg.clock.sec = seconds
            clock.receive(msg)
        self.assertTrue(math.isclose(clock.elapsed, 2.))

    def test_cli_preserves_visibility_and_stationary_settings(self):
        args, path = parse_args(["--speed", "0", "--delay", "2", "--visible-for", "4",
                                 "--point", "1", "2", "--point", "3", "4"])
        self.assertEqual((args.speed, args.delay, args.visible_for), (0., 2., 4.))
        self.assertEqual(path.at(0.), (1., 2.))


if __name__ == "__main__":
    unittest.main()
