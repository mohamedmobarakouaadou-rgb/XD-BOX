"""Offline only. No SocketCAN interface is opened."""
import struct
import time
import unittest
from dataclasses import replace

from controls import Pad, Step
from engine import Link
from feedback import Bus, Feed, FRAME, ANGLES, DRIVERS, STATUS
from hardware import Session, preflight, packets, gripper_ok, ENABLE, STANDBY, MOVE_J

Q = (.099, .022, -.127, 0., 0., 0.)
TEACH = bytes.fromhex("02 00 00 02 00 00 00 00")
IDLE = bytes.fromhex("00 00 01 02 00 00 00 00")
CAN = bytes.fromhex("01 00 01 02 00 00 00 00")
RANGES = ((-150, 150), (0, 180), (-170, 0), (-100, 100), (-70, 70), (-170, 170))
L1 = Pad(held=True)
COMBO = Pad(held=True, options=True)
DIAG = Pad(held=True, axes=(1, 1, -1, 1, 1, 1))


class Fake(Feed):
    def __init__(self):
        super().__init__()
        self.sock = self
        self.written = []
        self.fail = False
        self.firmware = bytearray(b"S-V1.9-0")
        self.data.update({0x47B: bytes([2]*6+[0, 0]), 0x47E: bytes([100, 100]+[0]*6)})
        for j, (lo, hi) in enumerate(RANGES, 1):
            self.ingest(0x473, struct.pack(">BhhHx", j, 10*hi, 10*lo, 300), time.time())
        self.update()

    def update(self, status=TEACH, q=Q, flags=64):
        t = time.time()
        self.ingest(STATUS, status, t)
        for i, n in enumerate(ANGLES):
            self.ingest(n, struct.pack(">ii", *(round(v*1000) for v in q[2*i:2*i+2])), t)
        for n in DRIVERS:
            self.ingest(n, bytes(5)+bytes([flags, 0, 0]), t)
        self.ingest(0x2A8, struct.pack(">ihBB", 21000, 0, 192, 0), t)
        return self.snapshot(t)

    def send(self, raw):
        if self.fail:
            self.fail = False
            raise OSError("Synthetic send failure")
        n, dlc, data = FRAME.unpack(raw)
        if dlc != 8:
            raise AssertionError("wrong length")
        self.written.append((n, data))
        return len(raw)

    def drain(self):
        pass

    def listen(self, seconds):
        return self.update()

    check = Bus.check


class FeedbackTests(unittest.TestCase):
    def setUp(self):
        self.bus = Fake()

    def test_Dec24_snapshot_blocks_live_without_writing(self):
        self.bus.data[0x47B] = bytes(8)
        pose = replace(self.bus.update(), grip=-1.6, grip_flags=64)
        with self.assertRaisesRegex(RuntimeError, "Collision"):
            Session(self.bus, pose)
        self.assertFalse(gripper_ok(pose, 100))
        self.assertFalse(self.bus.written)

    def test_queries_cannot_send_motion_or_config(self):
        Bus.query(self.bus)
        queries = self.bus.written
        self.assertEqual(queries[0], (0x4af, b"\x01" + bytes(7)))
        self.assertEqual(queries[1:7], [(0x472, bytes([i, 1])+bytes(6)) for i in range(1, 7)])
        self.assertEqual(queries[7:], [(0x477, bytes([v,0,0,0,3,0,0,0])) for v in (4, 2)])

    def test_stale_frames_are_independent(self):
        for n in (STATUS, *ANGLES, *DRIVERS):
            self.bus.update()
            self.bus.stamps[n] -= .3
            with self.assertRaisesRegex(RuntimeError, f"0x{n:X}"):
                self.bus.snapshot(time.time())

    def test_controller_ranges_and_incomplete_profile(self):
        limits = self.bus.limits()
        self.assertEqual(limits[3:], ((-89, 89), (-70, 70), (-165, 165)))
        self.bus.ranges[1] = (-150, 3276.7, 300)
        with self.assertRaises(RuntimeError):
            self.bus.limits()
        del self.bus.ranges[1]
        with self.assertRaises(RuntimeError):
            self.bus.limits()

    def test_drive_errors_latch_and_competing_controller(self):
        for n in [0x191, 0x150, 0x151, 0x156, 0x471, 0x47A, 0x181, 0x265]:
            f = Fake()
            f.ingest(n, bytes([1]*8), time.time())
            f.update()
            with self.assertRaises(RuntimeError):
                f.check()

    def test_no_start_when_wrong_firmware_moving_or_recording(self):
        p = self.bus.update()
        for bad in (replace(p, status=bytes.fromhex("0200000100000000")),
                    replace(p, status=bytes.fromhex("0200000201000000")),
                    replace(p, q=(1., *Q[1:])), replace(p, drivers=(0,64)*3)):
            with self.assertRaises(RuntimeError):
                preflight(self.bus, bad)
        self.bus.firmware = bytearray(b"S-V1.8-8")
        with self.assertRaises(RuntimeError):
            preflight(self.bus, p)
        self.assertFalse(self.bus.written)

    def test_gripper_requires_positive_calibration_and_width_mode(self):
        for width, flag, mode in ((0, 64, 0), (0, 192, 1), (-1600, 192, 0), (100001, 192, 0)):
            self.bus.ingest(0x2a8, struct.pack(">ihBB", width, 1, flag, mode), time.time())
            self.assertFalse(gripper_ok(self.bus.snapshot(time.time()), 100))
        self.assertFalse(gripper_ok(self.bus.update(), 70))


class LivePathTests(unittest.TestCase):
    def setUp(self):
        self.bus = Fake()
        self.pose = self.bus.update()
        self.s = Session(self.bus, self.pose)

    def tick(self, pad, *, age=.001, released=False):
        return self.s.tick(pad, self.pose, .02, time.monotonic(), released, age)

    def setup_combo(self):
        self.tick(Pad())
        self.tick(Pad(options=True))
        self.tick(COMBO)
        self.assertFalse(self.bus.written)
        self.s.since -= 1.6
        self.tick(COMBO)
        self.assertEqual(self.bus.written, [(0x151, STANDBY)])

    def start(self):
        self.setup_combo()
        self.pose = self.bus.update(IDLE, flags=0)
        self.tick(COMBO)
        self.assertEqual(self.bus.written[-1], (0x471, ENABLE))
        self.pose = self.bus.update(IDLE)
        self.tick(COMBO)
        self.assertEqual(self.bus.written[2], (0x151, MOVE_J))
        holds = self.bus.written[3:]
        self.assertEqual([n for n, _ in holds], [0x155, 0x156, 0x157])
        self.assertEqual(struct.unpack(">iiiiii", b"".join(d for _, d in holds)), (99, 22, -127, 0, 0, 0))
        self.pose = self.bus.update(CAN)
        self.tick(COMBO)
        self.assertEqual(self.tick(DIAG).state, "HOLD")
        self.assertEqual(self.tick(Pad()).state, "READY")
        self.bus.written.clear()
        self.tick(L1)

    def test_held_combo_at_start_and_interrupted_setup(self):
        for _ in range(120):
            self.tick(COMBO)
        self.assertFalse(self.bus.written)
        self.setup_combo()
        with self.assertRaisesRegex(RuntimeError, "interrupted"):
            self.tick(Pad())
        self.assertEqual(len(self.bus.written), 1)

    def test_direct_joint_path_diagonal_idle_and_release(self):
        self.start()
        self.assertFalse(self.bus.written)
        for _ in range(200):
            step = self.tick(DIAG)
            self.assertEqual(step.state, "ACTIVE")
            self.pose = self.bus.update(CAN, step.q)
        self.assertEqual(len(self.bus.written), 600)
        self.assertEqual([n for n, d in self.bus.written], [0x155, 0x156, 0x157]*200)
        self.assertTrue(all(abs(q-q0) > 7.5 for q, q0 in zip(self.pose.q, Q)))
        self.tick(L1)
        count = len(self.bus.written)
        for _ in range(200):
            self.tick(L1)
        self.assertEqual(len(self.bus.written), count)
        self.assertEqual(self.tick(DIAG).state, "ACTIVE")
        self.s.input_lost(self.pose)
        self.assertEqual(self.tick(DIAG).state, "HOLD")
        self.assertEqual(len(self.bus.written), count+6)

    def test_release_write_failure_still_attempts_measured_hold(self):
        self.start()
        self.tick(replace(DIAG, open=1))
        self.assertEqual(self.bus.written[-1], (0x159, struct.pack(">iHBB", 21200, 200, 1, 0)))
        self.bus.fail = True
        with self.assertRaises(OSError):
            self.tick(Pad())
        self.s.stop()
        self.assertEqual([n for n,_ in self.bus.written], [0x155,0x156,0x157,0x159]*2)
        self.assertEqual(self.bus.written[-1][1], struct.pack(">iHBB", 21000, 200, 1, 0))

    def test_stale_before_send_and_fault_do_not_write(self):
        self.start()
        with self.assertRaisesRegex(RuntimeError, "Expired"):
            self.tick(DIAG, age=.1)
        self.bus.ingest(0x191, bytes(8), time.time())
        with self.assertRaises(RuntimeError):
            self.tick(L1)
        self.assertFalse(self.bus.written)

    def test_no_hold_sent_over_another_writer(self):
        self.start()
        self.tick(DIAG)
        self.bus.ingest(0x151, MOVE_J, time.time())
        with self.assertRaises(RuntimeError):
            self.s.stop()
        self.assertEqual(len(self.bus.written), 3)

    def test_untouched_axes_are_not_commanded_to_follow_drift(self):
        self.start()
        stick = Pad(held=True, axes=(1, 0, 0, 0, 0, 0))
        self.tick(stick)
        for i in range(1, 20):
            self.pose = self.bus.update(CAN, (Q[0], Q[1]+.02*i, *Q[2:]))
            self.assertEqual(self.tick(stick).q[1], Q[1])
        self.pose = self.bus.update(CAN, (Q[0], Q[1]+.42, *Q[2:]))
        with self.assertRaisesRegex(RuntimeError, "drift"):
            self.tick(stick)

    def test_invalid_packet_rejected_before_transmit(self):
        for q in [Q[:4], (100, *Q[1:]), (float("nan"), *Q[1:])]:
            with self.assertRaises((RuntimeError, ValueError)):
                packets(Step("ACTIVE", "", q), self.pose, self.bus.limits(), True)
        with self.assertRaises(RuntimeError):
            packets(Step("ACTIVE", "", Q, 20), self.pose, self.bus.limits(), True)


class LinkTests(unittest.TestCase):
    def test_repeated_or_delayed_report_cannot_extend_lease(self):
        link = Link()
        raw = bytes([1,128,128,128,128,8,1]+[0]*57)
        packet = [0,1,.003,0,raw.hex()]
        self.assertTrue(link.parse(packet, 1., .001)[0].held)
        self.assertIsNone(link.parse(packet, 1.081, .001)[0])
        self.assertIsNone(link.parse(packet, 1.31, .001)[0])
        packet[1] += 1
        self.assertIsNone(link.parse(packet, 1.33, .001)[0])
        packet[4] = bytes([1,128,128,128,128,8]+[0]*58).hex()
        for i in range(14):
            packet[1] += 1
            recovered = link.parse(packet, 1.35+.02*i, .001)[0]
        self.assertEqual(recovered, Pad())
        packet[0] = -1
        with self.assertRaises(RuntimeError):
            link.parse(packet, 1.34, .001)
