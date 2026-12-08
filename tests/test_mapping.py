import importlib.util
from pathlib import Path
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]


def load(path):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Wrist(unittest.TestCase):
    def test_origin_and_unlimited_translation(self):
        w = load(ROOT / "mapping/wrist_pose.py")
        axes = w.forward_axes([0, 3])
        p0 = np.array([1., 2., 3.])
        start = np.array([0.7, 0.2, 1.])
        base_r = Rotation.from_euler("x", .5).as_matrix()
        r0 = Rotation.from_euler("z", .3).as_matrix()
        p, r = w.map_pose(p0, r0, p0, r0, start, base_r, axes)
        np.testing.assert_allclose(p, start)
        np.testing.assert_allclose(r, base_r, atol=1e-12)
        delta_rot = Rotation.from_euler("y", .8).as_matrix()
        p, r = w.map_pose(p0 + [0., 2., 1.], delta_rot @ r0,
                          p0, r0, start, base_r, axes)
        np.testing.assert_allclose(p - start, [2., 0., 1.])
        np.testing.assert_allclose(r, axes @ delta_rot @ axes.T @ base_r, atol=1e-12)

    def test_invalid_forward(self):
        w = load(ROOT / "mapping/wrist_pose.py")
        with self.assertRaises(ValueError):
            w.forward_axes([0, 0])


if __name__ == "__main__":
    unittest.main()
