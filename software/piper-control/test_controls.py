"""Synthetic DS4 reports and measured joint samples only. No device or bus."""

from math import inf, nan
import unittest

from controls import Jog, LEAD, Pad, ZERO, axis, validate


LIMITS = ((-150, 150), (0, 180), (-170, 0), (-89, 89), (-89, 89), (-165, 165))
POSE = (21, 75, -80, 30, 44, -59)
DT = 0.02
L1 = Pad(held=True)
J1 = Pad(held=True, axes=(1, 0, 0, 0, 0, 0))


def report(sticks=(128,) * 4, face=8, buttons=0, system=0, l2=0, r2=0):
    return bytes([1, *sticks, face, buttons, system, l2, r2]) + bytes(54)


class PadTests(unittest.TestCase):
    def test_axis_endpoints_dead_zone_and_monotonic_curve(self):
        curve = [axis(i) for i in range(256)]
        self.assertEqual(curve, sorted(curve))
        self.assertEqual((curve[0], curve[-1]), (-1, 1))
        self.assertEqual([i for i, v in enumerate(curve) if not v], list(range(112, 145)))
        self.assertTrue(Pad.parse(report((112, 144, 127, 128), l2=20, r2=20)).neutral())
        self.assertFalse(Pad.parse(report(l2=21)).neutral())
        self.assertFalse(Pad.parse(report(r2=21)).neutral())

    def test_wired_mapping_diagonals_and_buttons(self):
        for hat, dpad in enumerate(((0, -1), (1, -1), (1, 0), (1, 1), (0, 1),
                                    (-1, 1), (-1, 0), (-1, -1), (0, 0))):
            pad = Pad.parse(report((0, 255, 0, 255), hat, 3, l2=255))
            self.assertEqual(pad.axes, (1, -1, 1, *dpad, -1))
            self.assertTrue(pad.held and pad.precision)
            self.assertEqual((pad.close, pad.open), (1, 0))
        self.assertEqual(Pad.parse(report(r2=255)), Pad(open=1))
        self.assertEqual(Pad.parse(report(system=1)), Pad(stop=True))
        self.assertEqual(Pad.parse(report(buttons=32)), Pad(options=True))
        self.assertEqual(Pad.parse(report(face=24)), Pad(square=True))
        self.assertEqual(Pad.parse(report(face=40)), Pad(slower=True))
        self.assertEqual(Pad.parse(report(face=136)), Pad(faster=True))

    def test_invalid_reports(self):
        for raw in (b"", report()[:-1], report() + b"x", b"\x11" + report()[1:], report(face=9)):
            with self.assertRaises(ValueError):
                Pad.parse(raw)


class JogTests(unittest.TestCase):
    def setUp(self):
        self.jog = Jog(LIMITS, sim=True)

    def tick(self, pad, q=POSE, grip=40, dt=DT, **kwargs):
        return self.jog.tick(pad, q, grip, dt, **kwargs)

    def arm(self, q=POSE):
        self.assertEqual(self.tick(Pad(), q).state, "READY")
        start = self.tick(L1, q)
        self.assertEqual(start.state, "ARMED")
        self.assertIsNone(start.q)
        self.assertIsNone(start.width)

    def test_neutral_release_then_fresh_press_required(self):
        for pad in (L1, J1, Pad(open=1), L1, Pad(), J1, L1, J1):
            step = self.tick(pad)
            self.assertIsNone(step.q)
            self.assertIsNone(step.width)
            self.assertFalse(self.jog.active)
        self.arm()
        self.assertEqual(self.tick(J1).state, "ACTIVE")

    def test_all_six_joints_in_one_continuous_diagonal(self):
        self.arm()
        q = POSE
        diagonal = Pad.parse(report((0, 255, 255, 0), face=1, buttons=1))
        for _ in range(250):
            step = self.tick(diagonal, q)
            self.assertEqual(step.state, "ACTIVE")
            for prev, value, direction in zip(q, step.q, (1, -1, -1, 1, -1, 1)):
                self.assertGreater((value - prev) * direction, 0)
                self.assertLessEqual(abs(value - prev), self.jog.speed * DT + 1e-9)
            q = step.q
        for before, after in zip(POSE, q):
            self.assertGreater(abs(after - before), 24)

    def test_center_then_wait_five_seconds_without_auto_pause(self):
        self.arm()
        q = self.tick(J1).q
        self.assertEqual(self.tick(L1, q).q, q)
        for _ in range(250):
            idle = self.tick(L1, q)
            self.assertEqual(idle.state, "ARMED")
            self.assertIsNone(idle.q)
        self.assertGreater(self.tick(J1, q).q[0], q[0])

    def test_each_end_stop_allows_other_axes_and_immediate_reversal(self):
        for idx in range(6):
            for sign in (-1, 1):
                with self.subTest(joint=idx + 1, direction=sign):
                    q = list(POSE)
                    q[idx] = LIMITS[idx][int(sign > 0)]
                    self.arm(tuple(q))
                    step = self.tick(Pad(held=True, axes=(sign,) * 6), tuple(q))
                    self.assertEqual(step.state, "ACTIVE")
                    self.assertIn(f"J{idx+1}", step.note)
                    for j in range(6):
                        if j == idx:
                            self.assertEqual(step.q[j], q[j])
                        else:
                            self.assertGreater((step.q[j] - q[j]) * sign, 0)
                    back = self.tick(Pad(held=True, axes=(-sign,) * 6), step.q)
                    self.assertLess((back.q[idx] - q[idx]) * sign, 0)
                    self.tick(Pad(), back.q)

    def test_slow_tracking_caps_lead_and_reverses_from_measured_pose(self):
        self.arm()
        for _ in range(20):
            goal = self.tick(J1).q
            self.assertLessEqual(goal[0] - POSE[0], LEAD + 1e-9)
        self.assertAlmostEqual(goal[0] - POSE[0], LEAD)
        reverse = self.tick(Pad(held=True, axes=(-1, 0, 0, 0, 0, 0)))
        self.assertLess(reverse.q[0], POSE[0])
        self.assertLess(POSE[0] - reverse.q[0], 0.01)

    def test_stalled_feedback_times_out_instead_of_accumulating(self):
        self.arm()
        with self.assertRaisesRegex(RuntimeError, "J1"):
            for _ in range(55):
                self.assertLessEqual(self.tick(J1).q[0], POSE[0] + LEAD)

    def test_slower_but_moving_joint_does_not_pause_all_axes(self):
        self.arm()
        q = POSE
        for _ in range(300):
            step = self.tick(Pad(held=True, axes=(1, 1, 0, 0, 0, 0)), q)
            self.assertEqual(step.state, "ACTIVE")
            self.assertLessEqual(step.q[0] - q[0], LEAD + 1e-9)
            q = (q[0] + .2 * (step.q[0]-q[0]), *step.q[1:])
        self.assertGreater(q[0] - POSE[0], 22)
        self.assertGreater(q[1] - POSE[1], 28)

    def test_variable_cadence_with_moderate_lag_and_one_axis_centered(self):
        self.arm()
        q = POSE
        for i in range(300):
            interval = (0.017, 0.023, 0.020)[i % 3]
            pad = Pad(held=True, axes=(1, 1 if i < 150 else 0, 0, 0, 0, 0))
            step = self.tick(pad, q, dt=interval)
            self.assertEqual(step.state, "ACTIVE")
            self.assertTrue(0 < step.q[0] - q[0] <= LEAD)
            if i >= 150:
                self.assertEqual(step.q[1], q[1])
            # Synthetic plant follows half the outstanding error per sample.
            q = tuple((x + y) / 2 for x, y in zip(q, step.q))
        self.assertGreater(q[0] - POSE[0], 29)
        self.assertGreater(q[1] - POSE[1], 14)
        self.assertLess(q[1] - POSE[1], 15)

    def test_valid_long_cycle_cannot_replay_the_entire_displacement(self):
        self.arm()
        previous = POSE
        for _ in range(12):
            goal = self.tick(J1, previous, dt=0.075).q
            self.assertLessEqual(goal[0] - previous[0], self.jog.speed * 0.025 + 1e-9)
            previous = goal

    def test_unexpected_motion_on_another_axis_ends_jog(self):
        self.arm()
        self.tick(J1)
        with self.assertRaisesRegex(RuntimeError, "tracking"):
            self.tick(J1, (*POSE[:-1], POSE[-1] + 1))

    def test_hold_is_one_measured_command_then_no_targets(self):
        self.arm()
        self.tick(Pad(held=True, axes=J1.axes, close=1))
        held = self.tick(Pad(), grip=39.98)
        self.assertEqual((held.q, held.width), (POSE, 39.98))
        idle = self.tick(Pad())
        self.assertIsNone(idle.q)
        self.assertIsNone(idle.width)
        self.assertIsNone(self.tick(J1).q)

    def test_release_between_polls_and_options_disarm(self):
        for pad, released in ((J1, True), (Pad(held=True, options=True), False)):
            self.arm()
            self.tick(J1)
            step = self.tick(pad, released=released)
            self.assertEqual((step.state, step.q), ("HOLD", POSE))
            self.assertIsNone(self.tick(L1).q)
            self.assertIsNone(self.tick(J1).q)
            self.assertFalse(self.jog.active)
        self.arm()
        self.assertGreater(self.tick(J1).q[0], POSE[0])

    def test_speed_and_mode_only_change_on_centered_disarmed_edges(self):
        base = self.jog.speed
        self.tick(Pad(slower=True))
        self.assertLess(self.jog.speed, base)
        self.tick(Pad(faster=True))
        self.tick(Pad(faster=True))
        self.assertEqual(self.jog.speed, base)
        self.tick(Pad(square=True, axes=J1.axes))
        self.assertEqual(self.jog.mode, "Joints")
        self.arm()
        self.tick(Pad(held=True, square=True, faster=True))
        self.assertEqual((self.jog.mode, self.jog.speed), ("Joints", base))
        self.tick(Pad())
        self.tick(Pad(square=True))
        self.tick(Pad(square=True))
        self.assertEqual(self.jog.mode, "Tool")
        self.arm()
        step = self.tick(Pad(held=True, axes=(0.4,) * 6))
        self.assertEqual(step.state, "ACTIVE")
        validate(step.q, LIMITS)

    def test_precision_modifier_scales_both_joint_and_trigger(self):
        self.arm()
        normal = self.tick(Pad(held=True, axes=J1.axes, open=1))
        self.arm()
        fine = self.tick(Pad(held=True, axes=J1.axes, open=1, precision=True))
        self.assertAlmostEqual(fine.q[0] - POSE[0], (normal.q[0] - POSE[0]) / 5)
        self.assertAlmostEqual(fine.width - 40, (normal.width - 40) / 5)

    def test_gripper_bounds_conflicts_missing_feedback_and_release(self):
        self.arm()
        self.assertIsNone(self.tick(Pad(held=True, open=1), grip=None).width)
        self.assertIsNone(self.tick(Pad(held=True, open=1, close=1)).width)
        self.assertEqual(self.tick(Pad(held=True, open=1), grip=99.99).width, 100)
        self.assertEqual(self.tick(Pad(held=True, close=1), grip=0.01).width, 0)
        self.assertEqual(self.tick(Pad(held=True, close=1, open=1), grip=0.01).width, 0.01)
        self.assertIsNone(self.tick(L1).width)
        self.assertIsNone(self.tick(Pad(close=1)).width)

    def test_trigger_already_held_cannot_arm(self):
        self.tick(Pad())
        for pad in (Pad(held=True, close=1), L1, Pad(held=True, open=1)):
            self.assertIsNone(self.tick(pad).width)
            self.assertFalse(self.jog.active)
        self.arm()
        self.assertGreater(self.tick(Pad(held=True, open=1)).width, 40)

    def test_malformed_values_late_samples_and_stop(self):
        for values in (dict(q=POSE[:-1]), dict(q=(nan,) * 6), dict(q=(181,) * 6),
                       dict(grip=-0.01), dict(grip=nan), dict(grip=101),
                       dict(dt=0), dict(dt=nan), dict(dt=0.081)):
            with self.subTest(values=values), self.assertRaises(ValueError):
                self.tick(Pad(), **values)
        for pad in (Pad(axes=ZERO[:-1]), Pad(axes=(inf,) * 6), Pad(axes=(1.1,) * 6),
                    Pad(open=-0.1), Pad(close=nan)):
            with self.assertRaises(ValueError):
                self.tick(pad)
        self.arm()
        with self.assertRaisesRegex(RuntimeError, "PS"):
            self.tick(Pad(held=True, axes=J1.axes, stop=True))
