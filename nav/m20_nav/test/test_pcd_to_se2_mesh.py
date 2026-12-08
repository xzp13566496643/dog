import importlib.util
from pathlib import Path
import tempfile
import unittest

import numpy as np


MODULE = Path(__file__).parents[1] / "scripts" / "pcd_to_se2_mesh.py"
SPEC = importlib.util.spec_from_file_location("pcd_to_se2_mesh", MODULE)
converter = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(converter)


class PcdToSe2MeshTest(unittest.TestCase):
    def test_reads_polygons_and_triangulates_fan(self):
        contents = """# vtk DataFile Version 3.0
fixture
ASCII
DATASET POLYDATA
POINTS 4 float
0 0 0  1 0 0
1 1 0  0 1 0
POLYGONS 1 5
4 0 1 2 3
"""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "mesh.vtk"
            path.write_text(contents)
            vertices, triangles = converter.read_vtk_polydata(path)
        self.assertEqual(vertices.shape, (4, 3))
        np.testing.assert_array_equal(triangles, [[0, 1, 2], [0, 2, 3]])

    def test_cleans_edges_and_rewinds_downward_faces(self):
        vertices = np.asarray([
            [0, 0, 0], [0, 1, 0], [1, 0, 0], [2, 0, 0]], dtype=np.float32)
        triangles = np.asarray([[0, 1, 2], [0, 2, 3]], dtype=np.int64)
        cleaned, rejected, rewound = converter.clean_triangles(
            vertices, triangles, max_edge_m=1.5)
        self.assertEqual(rejected, 1)
        self.assertEqual(rewound, 1)
        normal = np.cross(
            vertices[cleaned[0, 1]] - vertices[cleaned[0, 0]],
            vertices[cleaned[0, 2]] - vertices[cleaned[0, 0]])
        self.assertGreater(normal[2], 0)

    def test_partitions_and_uses_local_indices(self):
        vertices = np.asarray([
            [0, 0, 0], [.2, 0, 0], [0, .2, 0],
            [1.3, 0, 0], [1.5, 0, 0], [1.3, .2, 0]], dtype=np.float32)
        triangles = np.asarray([[0, 1, 2], [3, 4, 5]], dtype=np.int64)
        arrays = converter.block_arrays(vertices, triangles, block_size_m=1.2)
        self.assertEqual(arrays["keys"].shape, (2, 3))
        self.assertEqual(arrays["trajectory"].shape, (0, 8))
        self.assertEqual(arrays["v0"].shape, (3, 3))
        self.assertLess(int(arrays["t1"].max()), len(arrays["v1"]))


if __name__ == "__main__":
    unittest.main()
