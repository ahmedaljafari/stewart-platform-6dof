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

    def test_shared_travel_rule_protects_strokes_and_rod_ends(self):
        # The CAD limits the upper rod ends to 15 deg of tilt from rest. stewart.py does not
        # check that, so make sure every pose the shared-travel rule accepts stays inside it.
        def leg_directions(pose):
            r = stewart.rotation(*pose[3:])
            legs = stewart.HOME + pose[:3] + stewart.PLATFORM @ r.T - stewart.BASE
            return (legs / np.linalg.norm(legs, axis=1)[:, None]) @ r  # in the platform's frame

        rest = leg_directions(np.zeros(6))
        rng = np.random.default_rng(1)
        for _ in range(5000):
            pose = rng.dirichlet(np.full(6, 0.3)) * rng.choice([-1, 1], 6) * stewart.AXIS_LIMITS
            self.assertTrue(stewart.within_limits(pose[:3], pose[3:]), pose)
            tilt = np.degrees(np.arccos(np.clip(np.sum(leg_directions(pose) * rest, axis=1), -1, 1)))
            self.assertLess(tilt.max(), 15, pose)

    def test_combined_full_travel_is_rejected(self):
        self.assertFalse(stewart.within_limits([80, 0, 58], [0, 0, 0]))


if __name__ == "__main__":
    unittest.main()
