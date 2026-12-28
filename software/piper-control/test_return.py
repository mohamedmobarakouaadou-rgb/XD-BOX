"""Integration checks of the live writer using an in-memory CAN adapter only."""
import struct
import time
import unittest
from dataclasses import replace

from controls import Pad
from engine import inspection
from hardware import Session, MOVE_J
from test_hardware import Fake, CAN, COMBO, L1, DIAG

HOME = Pad(held=True, circle=True)
TEST = Pad(held=True, square=True)
READING = (.099, .022, -.057, 0., 0., 0.)
AWAY = (4., 5., -3., .9, -2., 6.)


class ReturnTests(unittest.TestCase):
    def start(self, q=AWAY):
        self.bus = Fake()
        self.q = q
        self.s = Session(self.bus, self.bus.update(CAN, q))
        self.tick(Pad())
        self.tick(COMBO)
        self.s.since -= 1.6
        self.tick(COMBO)
        self.tick(COMBO)
        self.assertEqual(self.tick(Pad()).state, "READY")
        self.bus.written.clear()

    def tick(self, pad, follow=True, released=False, reached=True):
        pose = self.bus.update(CAN, self.q)
        if not reached:
            pose = replace(pose, status=bytes.fromhex("0100010201000000"))
        before = len(self.bus.written)
        step = self.s.tick(pad, pose, .02, time.monotonic(), released)
        writes = self.bus.written[before:]
        if writes:
            if self.s.stage == "CAN":
                self.assertEqual(writes[0], (0x151, MOVE_J))
                writes = writes[1:]
            self.assertEqual([n for n,d in writes], [0x155,0x156,0x157])
            raw = struct.unpack(">6i", b"".join(d for _,d in writes))
            next_q = tuple(v/1000 for v in raw)
            self.assertLessEqual(max(abs(a-b) for a,b in zip(next_q, self.q)), .181)
            if follow:
                self.q = next_q
        return step

    def begin(self, combo=HOME):
        for _ in range(63):
            self.tick(combo)
        self.assertTrue(self.s.joint_pending)

    def test_exact_bench_feedback_still_blocks_detection_off(self):
        bus = Fake()
        bus.data[0x47B] = bytes(8)
        view = inspection(bus, bus.update(CAN, READING))
        self.assertTrue(view["aligned"])
        self.assertEqual(view["levels"], [0]*6)
        self.assertEqual(view["state"], "BLOCKED")
        self.assertEqual(view["drives"], 6)
        self.assertEqual(bus.written, [])

    def test_circle_usb_mapping(self):
        r = bytes([1, 128, 128, 128, 128, 0x48, 1]) + bytes(57)
        self.assertEqual(Pad.parse(r), HOME)

    def test_small_base_test_returns_and_hands_off(self):
        self.start(READING)
        peak = READING[0]
        for i in range(300):
            step = self.tick(TEST)
            peak = max(peak, self.q[0])
            self.assertEqual(self.q[1:], READING[1:])
            if step.state == "TEST OK":
                break
        self.assertEqual(step.state, "TEST OK")
        self.assertAlmostEqual(peak, .599)
        self.assertEqual(self.q, READING)
        self.assertFalse(self.s.joint_pending)
        self.assertEqual(self.tick(DIAG).state, "HOLD")
        self.assertEqual(self.tick(Pad()).state, "READY")
        self.tick(L1)
        self.assertEqual(self.tick(DIAG).state, "ACTIVE")

    def test_test_only_near_zero(self):
        self.start()
        for _ in range(100):
            self.tick(TEST)
        self.assertFalse(self.bus.written)

    def test_end_gesture_returns_six_angles_and_locks_out_jogging(self):
        self.start()
        for i in range(400):
            prior = self.q
            step = self.tick(HOME)
            for a,b in zip(prior, self.q):
                self.assertLessEqual(abs(b), abs(a))
                self.assertLessEqual(abs(a-b), .0401)
            if step.state == "PARKED":
                break
        self.assertEqual(step.state, "PARKED")
        self.assertEqual(self.q, (0.,)*6)
        count = len(self.bus.written)
        for pad in (Pad(), L1, DIAG, TEST, HOME):
            self.assertEqual(self.tick(pad).state, "PARKED")
        self.assertEqual(count, len(self.bus.written))

    def test_home_tolerance_is_not_a_calibration_or_move(self):
        self.start(READING)
        for _ in range(90):
            step = self.tick(HOME)
        self.assertEqual(step.state, "PARKED")
        self.assertFalse(self.bus.written)

    def test_centering_or_releasing_alone_never_selects_zero(self):
        self.start()
        for pad in (L1,)*220 + (Pad(),)*220:
            self.tick(pad)
        self.assertFalse(self.bus.written)

    def test_interruptions_stop_and_require_release(self):
        for pad, edge in [(L1, False), (Pad(circle=True), False), (HOME, True),
                          (replace(HOME, open=1), False), (replace(DIAG, circle=True), False)]:
            with self.subTest(pad=pad, edge=edge):
                self.start()
                self.begin()
                for _ in range(12):
                    self.tick(HOME)
                before = self.q
                self.assertEqual(self.tick(pad, released=edge).state, "HOLD")
                for _ in range(100):
                    self.tick(HOME)
                self.assertEqual(before, self.q)
                self.assertIsNone(self.s.action)

    def test_cancel_during_countdown_writes_nothing(self):
        self.start()
        for _ in range(40):
            self.tick(HOME)
        self.tick(Pad())
        self.assertFalse(self.bus.written)

    def test_disconnect_during_return_holds_without_restarting(self):
        self.start()
        self.begin()
        self.s.input_lost(self.bus.update(CAN, self.q))
        self.assertFalse(self.s.joint_pending)
        mark = len(self.bus.written)
        for _ in range(90):
            self.tick(HOME)
        self.assertEqual(mark, len(self.bus.written))

    def test_no_writes_after_drive_fault(self):
        self.start()
        self.begin()
        self.bus.ingest(0x261, bytes(8), time.time())
        count = len(self.bus.written)
        with self.assertRaises(RuntimeError):
            self.tick(HOME)
        with self.assertRaises(RuntimeError):
            self.s.stop()
        self.assertEqual(count, len(self.bus.written))

    def test_cannot_report_home_if_stalled(self):
        self.start()
        with self.assertRaisesRegex(RuntimeError, "progress"):
            for _ in range(180):
                self.tick(HOME, follow=False)
        self.assertFalse(self.s.parked)

    def test_target_reached_status_is_required(self):
        self.start(READING)
        for _ in range(65):
            self.tick(HOME)
        with self.assertRaisesRegex(RuntimeError, "too long"):
            for _ in range(250):
                self.tick(HOME, reached=False)
        self.assertFalse(self.s.parked)
