"""PiPER-X feedback from one serial-numbered candleLight. No motor commands here."""
import json
import re
import socket
import struct
import subprocess
import time
from dataclasses import dataclass
from pathlib import Path

SERIAL = "002A001B4648570B20303731"
STATUS = 0x2A1
ANGLES = (0x2A5, 0x2A6, 0x2A7)
DRIVERS = tuple(range(0x261, 0x267))
OTHER_COMMANDS = set(range(0x150, 0x187)) | {0x191, 0x470, 0x471, 0x474, 0x475, 0x479, 0x47A, 0x47D}
WATCH = OTHER_COMMANDS | set(DRIVERS) | set(range(0x2A1, 0x2A9)) | {0x473, 0x4AF, 0x47E, 0x47B, 0x477}
FRAME = struct.Struct("=IB3x8s")
# Linux x86_64 SO_TIMESTAMPNS, SO_RXQ_OVFL
STAMP, DROPS = 35, 40
MODEL = ((-150, 150), (0, 180), (-170, 0), (-89, 89), (-89, 89), (-165, 165))
# The saved controller profile narrows J5. Live operation reads the limits anew.
BENCH = (*MODEL[:4], (-70, 70), MODEL[5])
MODES = {0: "Standby", 1: "CAN control", 2: "Teaching", 6: "Linkage", 7: "Playback"}


def find_adapter():
    for net in Path("/sys/class/net").glob("can*"):
        root = net.resolve().parents[2]
        try:
            identity = [ (root / key).read_text().strip() for key in ("idVendor", "idProduct", "serial") ]
        except FileNotFoundError:
            continue
        if identity == ["1d50", "606f", SERIAL]:
            return net
    raise RuntimeError("The expected candleLight adapter is absent from Ubuntu-22.04. See README.")


def adapter():
    net = find_adapter()
    link, = json.loads(subprocess.check_output(["ip", "-j", "-details", "link", "show", net.name]))
    data = link["linkinfo"]["info_data"]
    if ("UP" in link["flags"] and data.get("state") == "ERROR-ACTIVE"
            and data.get("bittiming", {}).get("bitrate") == 1_000_000):
        return net.name
    raise RuntimeError(f"{net.name} must be up, error-active and at 1 Mbit/s. See README.")


@dataclass(frozen=True)
class Pose:
    q: tuple
    status: bytes
    drivers: tuple
    grip: float | None
    grip_flags: int | None
    age: float
    xyz: tuple | None

    @property
    def mode(self):
        return MODES.get(self.status[0], f"Mode {self.status[0]}")

    def describe(self):
        s = self.status
        enabled = self.drivers.count(64)
        note = f"{self.mode} | {enabled}/6 drives enabled"
        if s[1] or any(s[6:]) or any(d & 0xbf for d in self.drivers):
            return f"{note} | Fault: {s.hex(' ')}. Check drive status."
        if s[0] == 2:
            note += " | Recording ended" if s[3] == 2 else f" | Teach state {s[3]}"
            note += ". Verify physical zero and wrist light off before changing mode."
        return note


class Feed:
    def __init__(self):
        self.data = {}
        self.stamps = {}
        self.firmware = bytearray()
        self.ranges = {}
        self.other = None
        self.fault = None
        self.running = False

    def ingest(self, n, d, ts):
        if n in OTHER_COMMANDS or (n == 0x477 and d[1:4] != b"\0\0\0"):
            self.other = f"Another CAN command seen (0x{n:X}). Close all other arm software."
            return
        if n == 0x4AF:
            self.firmware.extend(d)
            return
        if len(d) != 8:
            raise RuntimeError(f"Bad length on 0x{n:X}")
        if n == 0x473:
            joint, high, low, speed = struct.unpack(">BhhHx", d)
            self.ranges[joint] = (low / 10, high / 10, speed)
        if n == STATUS and (d[1] or any(d[6:]) or d[3] not in (0, 2) or
                            (self.running and (d[0] != 1 or d[2] != 1))):
            self.fault = f"Arm status changed (0x2A1 = {d.hex(' ')}). Check arm and mode."
        if n in DRIVERS and (d[5] & 0xbf or (self.running and d[5] != 64)):
            self.fault = f"J{n-0x260} drive error or disabled (0x{d[5]:02X})."
        self.data[n] = d
        self.stamps[n] = ts

    def fresh(self, number, now, ttl):
        return number in self.stamps and 0 <= now - self.stamps[number] <= ttl

    def snapshot(self, now):
        keys = (STATUS, *ANGLES)
        for n in (*keys, *DRIVERS):
            if not self.fresh(n, now, .25 if n in DRIVERS else .08):
                raise RuntimeError(f"Missing or stale CAN feedback 0x{n:X}. Check wiring and power.")
        if max(self.stamps[n] for n in keys)-min(self.stamps[n] for n in keys) > .030:
            raise RuntimeError("CAN joint pairs are too far apart in time.")
        d = self.data
        q = tuple(v / 1000 for n in ANGLES for v in struct.unpack(">ii", d[n]))
        drivers = tuple(d[n][5] for n in DRIVERS)
        width = flags = xyz = None
        if self.fresh(0x2A8, now, .08):
            raw, _, flags, mode = struct.unpack(">ihBB", d[0x2A8])
            if mode == 0:
                width = raw / 1000
        if all(self.fresh(n, now, .08) for n in (0x2A2, 0x2A3)):
            xyz = tuple(v / 1000 for v in struct.unpack(">iii", d[0x2A2] + d[0x2A3][:4]))
        age = now - min(self.stamps[n] for n in keys)
        return Pose(q, d[STATUS], drivers, width, flags, age, xyz)

    def profile(self):
        # The protocol uses an eight-character version field before build digits.
        match = re.search(rb"S-V\d\.\d-\d", self.firmware)
        firmware = match[0].decode() if match else "unknown"
        stroke = self.data.get(0x47E, bytes(8))[1]
        collision = list(self.data.get(0x47B, b"")[:6])
        return firmware, stroke, collision

    def limits(self):
        result = []
        for j, (lo, hi) in enumerate(MODEL, 1):
            if j not in self.ranges:
                raise RuntimeError(f"No J{j} angle limits reported by controller.")
            low, high, speed = self.ranges[j]
            if not (low < high and -200 <= low <= 0 <= high <= 200 and 0 < speed <= 400):
                raise RuntimeError(f"Invalid J{j} profile: {self.ranges[j]}.")
            if max(lo, low) >= min(hi, high):
                raise RuntimeError(f"No usable range on J{j}.")
            result.append((max(lo, low), min(hi, high)))
        return tuple(result)


class Bus(Feed):
    def __init__(self):
        super().__init__()
        self.name = adapter()
        self.sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        filters = b"".join(struct.pack("=II", n, 0xC00007FF) for n in WATCH)
        self.sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
        for option in (STAMP, DROPS):
            self.sock.setsockopt(socket.SOL_SOCKET, option, 1)
        self.sock.setblocking(False)
        self.sock.bind((self.name,))

    def drain(self):
        for _ in range(2000):
            try:
                raw, ancillary, flags, _ = self.sock.recvmsg(16, 128)
            except BlockingIOError:
                return
            if flags & (socket.MSG_CTRUNC | socket.MSG_TRUNC):
                raise RuntimeError("Truncated CAN packet.")
            ts = None
            for level, kind, cmsg in ancillary:
                if level == socket.SOL_SOCKET and kind == STAMP:
                    sec, ns = struct.unpack("@ll", cmsg)
                    ts = sec + ns * 1e-9
                if level == socket.SOL_SOCKET and kind == DROPS and struct.unpack("=I", cmsg)[0]:
                    raise RuntimeError("CAN receive queue overflow.")
            if ts is None:
                raise RuntimeError("Missing kernel CAN timestamp.")
            n, size, data = FRAME.unpack(raw)
            self.ingest(n, data[:size], ts)
        raise RuntimeError("CAN backlog. Session stopped.")

    def listen(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.drain()
            time.sleep(.003)
        self.drain()
        return self.snapshot(time.time())

    def check(self):
        if self.other or self.fault:
            raise RuntimeError(self.other or self.fault)

    def query(self):
        """Only firmware, configured joint limits, stroke and collision settings."""
        initial = self.listen(.4)
        self.check()
        if initial.status[4] or initial.status[0] not in (0, 1, 2):
            raise RuntimeError("Expected a stationary arm in standby, CAN or stopped teaching.")
        self.firmware.clear()
        self.ranges.clear()
        requests = [(0x4AF, b"\x01")]
        requests += [(0x472, bytes((j, 1))) for j in range(1, 7)]
        requests += [(0x477, bytes((param, 0, 0, 0, 3))) for param in (4, 2)]
        for n, d in requests:
            self.check()
            if self.sock.send(FRAME.pack(n, 8, d)) != 16:
                raise RuntimeError("CAN query failed.")
            self.listen(.04)
        pose = self.listen(.35)
        self.check()
        return pose


def report(request=False):
    bus = Bus()
    try:
        p = bus.query() if request else bus.listen(.6)
        print(f"{bus.name} / 1 Mbit/s / {p.describe()}")
        print("Status", p.status.hex(" "), "  Drive flags", bytes(p.drivers).hex(" "))
        print("J1..6 (deg)", p.q, "  CAN end XYZ (mm)", p.xyz)
        print("Jaw reading (mm)", p.grip, "  Flags", p.grip_flags)
        if bus.other:
            print(bus.other)
        if request:
            import math
            from hardware import preflight, gripper_ok
            from kinematics import points
            firmware, stroke, levels = bus.profile()
            print(f"Firmware {firmware} | Gripper stroke {stroke} mm | Collision levels {levels}")
            print("      CAN range       Allowed range (deg)")
            for j, (low, high) in enumerate(bus.limits(), 1):
                a, b, _ = bus.ranges[j]
                print(f"J{j}   {a:4g} .. {b:4g}        {low:4g} .. {high:4g}")
            if p.xyz:
                difference = math.dist(p.xyz, points(p.q)[-1])
                print(f"CAN end vs model flange: {difference:.1f} mm apart. Tool mode is simulation only.")
            if not gripper_ok(p, stroke):
                print("GRIPPER LOCKED - check stroke, width, drive and zero calibration.")
            try:
                preflight(bus, p)
            except (ValueError, RuntimeError) as exc:
                print("LIVE BLOCKED -", exc)
            else:
                print("Electronic checks passed. Verify mounting, model, stop and clearances separately.")
    finally:
        bus.sock.close()


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--query", action="store_true", help="Send diagnostic read requests only")
    try:
        report(parser.parse_args().query)
    except (OSError, RuntimeError, ValueError) as error:
        raise SystemExit(f"Check failed: {error}")
