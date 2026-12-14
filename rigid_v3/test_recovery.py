"""Offline wrist gate checks. Requires NumPy and SciPy only."""
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from input_recovery import Gate


class Recovery(unittest.TestCase):
    def setUp(self):
        self.gate = Gate()
        self.home = np.zeros(3)
        self.flat = np.eye(3)
        self.down = Rotation.from_euler("y", 90, degrees=True).as_matrix()
        self.assertEqual(self.read(0, self.flat), "ok")

    def read(self, t, rotation, offset=0.0):
        return self.gate.check(t, np.array([offset, 0., 0.]), rotation, self.home)

    def test_outlier_and_duplicate_do_not_move_reference(self):
        self.assertEqual(self.read(.02, self.down), "rotation")
        self.assertEqual(self.read(.02, self.down), "duplicate")
        self.assertEqual(self.read(.04, self.flat), "ok")

    def test_reacquire_without_returning_to_old_pose(self):
        states = [self.read(i * .02, self.down) for i in range(1, 12)]
        self.assertEqual(states.count("recover"), 1)
        self.assertEqual(states[-1], "ok")

    def test_range_gate_survives_dropout(self):
        for i in range(20):
            self.assertEqual(self.read(1 + i * .02, self.flat, 2.), "range")
        states = [self.read(2 + i * .02, self.flat, .35) for i in range(12)]
        self.assertIn("recover", states)
        self.assertEqual(states[-1], "ok")


if __name__ == "__main__":
    unittest.main()
