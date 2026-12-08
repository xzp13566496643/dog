import importlib.util
from pathlib import Path
import tempfile
import unittest

import numpy as np


SCRIPTS = Path(__file__).parents[1] / "scripts"
SPEC = importlib.util.spec_from_file_location(
    "open3d_dense_reconstruction", SCRIPTS / "open3d_dense_reconstruction.py")
module = importlib.util.module_from_spec(SPEC)
import sys
sys.path.insert(0, str(SCRIPTS))
SPEC.loader.exec_module(module)


class Open3dDenseReconstructionTest(unittest.TestCase):
    def test_support_filter_combines_distance_and_density(self):
        keep, threshold = module.supported_vertex_mask(
            [0.1, 0.2, 0.3, 0.1], [1.0, 2.0, 3.0, 4.0],
            max_distance=0.25, density_quantile=0.25)
        np.testing.assert_array_equal(keep, [False, True, False, True])
        self.assertAlmostEqual(threshold, 1.75)

    def test_output_directory_must_be_empty(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "candidate"
            output.mkdir()
            (output / "existing").write_text("keep")
            with self.assertRaises(FileExistsError):
                module.prepare_output(output)

    def test_rejects_invalid_support_distance(self):
        with self.assertRaises(ValueError):
            module.positive_finite(0.0, "distance")

    def test_height_colors_are_visible_and_bounded(self):
        colors = module.height_colors([[0, 0, 0], [0, 0, 1], [0, 0, 2]])
        self.assertEqual(colors.shape, (3, 3))
        self.assertTrue(np.all(colors >= 0.0))
        self.assertTrue(np.all(colors <= 1.0))
        self.assertFalse(np.allclose(colors[0], colors[-1]))


if __name__ == "__main__":
    unittest.main()
