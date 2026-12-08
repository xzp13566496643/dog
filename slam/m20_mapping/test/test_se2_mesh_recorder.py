import importlib.util
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest

import numpy as np


MODULE = Path(__file__).parents[1] / "scripts" / "se2_mesh_recorder.py"
SPEC = importlib.util.spec_from_file_location("se2_mesh_recorder", MODULE)
recorder = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(recorder)


def point(x, y, z):
    return SimpleNamespace(x=x, y=y, z=z)


def mesh(clear=False, triangles=(0, 1, 2)):
    return SimpleNamespace(
        header=SimpleNamespace(frame_id="map"),
        block_size_m=1.2,
        block_indices=[SimpleNamespace(x=1, y=2, z=3)],
        blocks=[SimpleNamespace(
            vertices=[point(0, 0, 0), point(1, 0, 0), point(0, 1, 0)],
            triangles=list(triangles))],
        clear=clear,
    )


def pose(stamp=1.0):
    sec = int(stamp)
    nanosec = round((stamp - sec) * 1e9)
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec)),
        pose=SimpleNamespace(
            position=point(1, 2, 3),
            orientation=SimpleNamespace(x=0, y=0, z=0, w=2)),
    )


class MeshRecorderTest(unittest.TestCase):
    def test_incremental_update_delete_and_clear(self):
        accumulator = recorder.MeshAccumulator()
        accumulator.update_mesh(mesh())
        self.assertIn((1, 2, 3), accumulator.blocks)
        accumulator.update_mesh(mesh(triangles=()))
        self.assertFalse(accumulator.blocks)
        accumulator.update_mesh(mesh())
        accumulator.update_mesh(mesh(clear=True))
        self.assertEqual(len(accumulator.blocks), 1)

    def test_snapshot_matches_global_planner_schema(self):
        accumulator = recorder.MeshAccumulator()
        accumulator.update_mesh(mesh())
        self.assertTrue(accumulator.update_pose(pose()))
        self.assertFalse(accumulator.update_pose(pose()))
        arrays = accumulator.snapshot()
        self.assertEqual(arrays["keys"].shape, (1, 3))
        self.assertEqual(arrays["v0"].shape, (3, 3))
        self.assertEqual(arrays["t0"].shape, (1, 3))
        self.assertAlmostEqual(np.linalg.norm(arrays["trajectory"][0, 4:]), 1.0)
        with tempfile.TemporaryDirectory() as directory:
            path = recorder.save_npz_atomic(Path(directory) / "mesh.npz", arrays)
            with np.load(path, allow_pickle=False) as saved:
                np.testing.assert_array_equal(saved["keys"], [[1, 2, 3]])
                self.assertEqual(saved["trajectory"].shape, (1, 8))

    def test_invalid_triangle_is_rejected_without_mutation(self):
        accumulator = recorder.MeshAccumulator()
        with self.assertRaisesRegex(ValueError, "out of range"):
            accumulator.update_mesh(mesh(triangles=(0, 1, 7)))
        self.assertFalse(accumulator.blocks)


if __name__ == "__main__":
    unittest.main()
