"""Kinematic checks use software only. Run python3 -m unittest test_kinematics."""

import unittest

import numpy as np
from numpy.testing import assert_allclose

from kinematics import finger_origins, flange_rotation, points, solve


Q = np.array([21, 75, -80, 30, 44, -59], dtype=float)
LIMITS = np.array([[-150, 150], [0, 180], [-170, 0], [-89, 89], [-89, 89], [-170, 170]])


def measured_twist(q, rates):
    """Differentiate the forward transform without using the solver Jacobian."""
    dt = 1e-5
    after = q + dt * np.array(rates)
    v = (np.array(points(after)[-1]) - points(q)[-1]) / dt
    r = np.array(flange_rotation(after)) @ np.array(flange_rotation(q)).T
    skew = (r - r.T) / (2 * dt)
    w = np.degrees([skew[2, 1], skew[0, 2], skew[1, 0]])
    return np.concatenate((v, w))


class KinematicsTests(unittest.TestCase):
    def test_piper_x_urdf_geometry(self):
        assert_allclose(points([0] * 6)[-1], [96.63802, 0, 216.80459], atol=1e-5)
        assert_allclose(points(Q), [
            [0, 0, 0], [0, 0, 123], [0, 0, 123],
            [-33.44312, -12.83760, 405.76997],
            [213.76140, 82.05533, 474.79246],
            [279.25487, 107.19591, 449.24499],
            [310.05363, 92.97565, 440.62986],
        ], atol=1e-5)

    def test_recorded_can_pose_is_not_the_urdf_flange(self):
        q = [0.099, 0.022, -0.127, 0, 0, 0]
        flange = np.array(points(q)[-1])
        assert_allclose(flange, [96.551, 0.167, 217.608], atol=0.001)
        self.assertGreater(np.linalg.norm(flange - [56.047, 0.096, 213.997]), 40)

    def test_wrist_axes(self):
        # J4 pitches in the shoulder plane, J5 turns towards negative base Y.
        pose = np.zeros(6)
        j4 = measured_twist(pose, [0, 0, 0, 1, 0, 0])
        j5 = measured_twist(pose, [0, 0, 0, 0, 1, 0])
        assert_allclose(j4[3:], [0, 1, 0], atol=1e-6)
        assert_allclose(j5[3:], [0.086982, 0, -0.99621], atol=1e-6)
        self.assertLess(j4[2], 0)
        self.assertLess(j5[1], 0)

    def test_flange_axes(self):
        r = np.array(flange_rotation(Q))
        assert_allclose(r.T @ r, np.eye(3), atol=1e-12)
        self.assertAlmostEqual(np.linalg.det(r), 1)
        xyz = np.array(points(Q))
        assert_allclose(xyz[-1] - xyz[-2], r[:, 2] * 35, atol=1e-6)
        spun = Q.copy()
        spun[5] += 90
        assert_allclose(points(spun), xyz)
        assert_allclose(np.array(flange_rotation(spun))[:, 0], r[:, 1])

    def test_gripper_mount(self):
        a, b = np.array(finger_origins(Q, 40))
        r = np.array(flange_rotation(Q))
        assert_allclose(a - b, r[:, 0] * 40)
        assert_allclose((a + b) / 2, points(Q)[-1] + r[:, 2] * 142.5)

    def test_each_axis_and_simultaneous_base_frame_twist(self):
        for request in [*np.diag([10, 10, 10, 3, 3, 3]), [5, -3, 7, 1, -2, 0.5]]:
            with self.subTest(request=request):
                rates = solve(Q, request, LIMITS, 20)
                assert_allclose(measured_twist(Q, rates), request, atol=0.1)

    def test_speed_limit_preserves_relative_rates(self):
        request = [20, -15, 10, 2, -5, 1]
        free = np.array(solve(Q, request, LIMITS, 60))
        slow = solve(Q, request, LIMITS, 1.5)
        assert_allclose(slow, free * 1.5 / np.abs(free).max())
        # J2 is one degree from its upper limit, more than the stopping
        # allowance for a 1.5 degree/s rate.
        close = LIMITS.copy()
        close[1, 1] = Q[1] + 1
        assert_allclose(solve(Q, np.array(request) * 5, close, 1.5), slow)

    def test_center_release_has_no_memory(self):
        start = solve(Q, [5] * 6, LIMITS, 12)
        self.assertNotEqual(start, [0] * 6)
        self.assertEqual(solve(Q, [0] * 6, LIMITS, 12), [0] * 6)
        self.assertEqual(solve(Q, [5] * 6, LIMITS, 12), start)

    def test_extended_elbow_rejects_impossible_lift_but_can_move_sideways(self):
        straight = [0, 90, np.degrees(-2.8380798), 0, 0, 0]
        self.assertEqual(solve(straight, [0, 0, 10, 0, 0, 0], LIMITS, 10), [0] * 6)
        rates = solve(straight, [0, 10, 0, 0, 0, 0], LIMITS, 10)
        self.assertGreater(measured_twist(straight, rates)[1], 9)

    def test_wrist_and_bounds(self):
        rng = np.random.default_rng(936)
        low, high = LIMITS.T
        for _ in range(150):
            pose = rng.uniform(low, high)
            edge = rng.integers(0, 6)
            pose[edge] = rng.choice(LIMITS[edge]) + rng.uniform(-0.02, 0.02)
            pose[4] = rng.choice([0, 1e-6, -1e-6, pose[4]])
            cap = rng.uniform(1, 20)
            rates = np.array(solve(pose, rng.normal(size=6) * 20, LIMITS, cap))
            self.assertTrue(np.isfinite(rates).all())
            self.assertLessEqual(np.abs(rates).max(), cap)
            step = pose + rates * 0.02
            self.assertTrue((step >= np.minimum(pose, low)).all())
            self.assertTrue((step <= np.maximum(pose, high)).all())

    def test_invalid_inputs(self):
        for args in (
            ([0] * 5, [1] * 6, LIMITS, 10),
            ([np.nan] * 6, [0] * 6, LIMITS, 10),
            (Q, [np.inf] * 6, LIMITS, 10),
            (Q, [[0]] * 6, LIMITS, 10),
            (Q, [0] * 6, LIMITS[:5], 10),
            (Q, [0] * 6, LIMITS[:, ::-1], 10),
            (Q, [1] * 6, LIMITS, 0),
            (Q, [1] * 6, LIMITS, np.nan),
        ):
            with self.subTest(args=args), self.assertRaises(ValueError):
                solve(*args)
