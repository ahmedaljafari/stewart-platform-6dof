import unittest

import numpy as np

import stewart


class StewartTest(unittest.TestCase):
    def test_rest_pose_has_no_stroke(self):
        np.testing.assert_allclose(stewart.strokes([0, 0, 0], [0, 0, 0]), 0, atol=1e-9)

    # Expected values below come from the 3D model's own solver.
    def test_lift(self):
        np.testing.assert_allclose(stewart.strokes([0, 0, 30], [0, 0, 0]), 27.58, atol=0.02)

    def test_yaw_alternates(self):
        s = np.sort(stewart.strokes([0, 0, 0], [0, 0, 12]))
        np.testing.assert_allclose(s, [-16.95] * 3 + [21.66] * 3, atol=0.02)

    def test_each_axis_limit_is_reachable(self):
        for axis, limit in enumerate(stewart.AXIS_LIMITS):
            for sign in (1, -1):
                pose = np.zeros(6)
                pose[axis] = sign * limit
                self.assertTrue(stewart.within_limits(pose[:3], pose[3:]), pose)

    def test_combined_full_travel_is_rejected(self):
        self.assertFalse(stewart.within_limits([80, 0, 58], [0, 0, 0]))


if __name__ == "__main__":
    unittest.main()
