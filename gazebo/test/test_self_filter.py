import unittest
from pathlib import Path
from runpy import run_path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
MODULE = run_path(str(ROOT / "scripts" / "gazebo_cloud_adapter.py"))
read_collisions = MODULE["read_collisions"]
robot_hits = MODULE["robot_hits"]
rotation = MODULE["rotation"]


class SelfFilterTest(unittest.TestCase):
    def test_m20_coverage(self):
        links = read_collisions((ROOT.parent / "description/urdf/M20.urdf").read_text())
        self.assertEqual(len(links), 17)
        self.assertEqual(sum(map(len, links.values())), 27)
        for limb in ("fl", "fr", "hl", "hr"):
            self.assertIn(limb + "_knee", links)
            self.assertIn(limb + "_wheel", links)

    def test_moving_cylinder_and_ground(self):
        links = read_collisions("""
<robot><link name="wheel"><collision>
  <origin rpy="1.5707963267948966 0 0"/>
  <geometry><cylinder radius=".09" length=".054"/></geometry>
</collision></link></robot>""")
        points = np.array([[.1, 0, 0], [0, 0, -.14], [-2, 0, 0], [-.4, .1, 0]])
        np.testing.assert_array_equal(
            robot_hits(points, links, {"wheel": (np.eye(3), np.zeros(3))}, .03),
            [True, False, False, False])
        # The wheel link has moved and rotated. The old return no longer
        # intersects it and a different point now falls on its collision.
        r = rotation(0, 0, 2**-.5, 2**-.5)
        t = -r @ np.array([-.4, 0, 0])
        np.testing.assert_array_equal(
            robot_hits(points, links, {"wheel": (r, t)}, .03),
            [False, False, False, True])

    def test_unsupported_geometry_is_not_silently_ignored(self):
        with self.assertRaisesRegex(ValueError, "unsupported mesh"):
            read_collisions("""<robot><link name="base"><collision><geometry>
                <mesh filename="body.stl"/></geometry></collision></link></robot>""")


if __name__ == "__main__":
    unittest.main()
