"""Ubuntu worker. One outstanding request, one newest HID sample, no replay queue."""
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import select
import sys
import time

from controls import Pad, Step, Jog
from feedback import Bus, BENCH
from kinematics import points, flange_rotation

PERIOD = .020
LEASE = .080
SIM_START = (21., 75., -80., 30., 44., -59.)


def emit(obj):
    line = json.dumps(obj, allow_nan=False, separators=(",", ":")).encode() + b"\n"
    if os.write(1, line) != len(line):
        raise RuntimeError("Incomplete dashboard packet.")


class Link:
    def __init__(self):
        self.seq = self.report = 0
        self.release = None
        self.first = None
        self.recovering = False
        self.neutral_since = None

    def expired(self):
        self.recovering = True
        self.neutral_since = None

    def parse(self, reply, now, latency):
        seq, report, age, release, raw = reply
        if seq != self.seq or type(report) is not int or report < self.report or type(release) is not int:
            raise RuntimeError("Unordered or invalid controller reply.")
        if not math.isfinite(age) or age < 0 or latency < 0:
            raise RuntimeError("Invalid HID timing.")
        if self.first is None or report != self.report:
            self.first = now - latency - age
        elapsed = max(now - self.first, age + latency)
        if latency >= .30:
            raise RuntimeError("WSL timeout. Session stopped.")
        if self.release is not None and release < self.release:
            raise RuntimeError("Controller session changed.")
        edge = self.release is not None and self.release != release
        self.report, self.release = report, release
        pad = Pad.parse(bytes.fromhex(raw))
        if elapsed >= LEASE:
            self.expired()
        if self.recovering:
            if elapsed >= LEASE or not pad.neutral() or pad.held or pad.buttons() or pad.options:
                self.neutral_since = None
            elif self.neutral_since is None:
                self.neutral_since = now
            elif now - self.neutral_since >= .25:
                self.recovering = False
        return (None if self.recovering else pad), edge, elapsed

    def read(self, view, expire):
        self.seq += 1
        then = time.monotonic()
        emit({"request": self.seq, "view": view})
        data = b""
        expired = False
        while not data.endswith(b"\n"):
            delay = (.30 if expired else LEASE) - (time.monotonic() - then)
            if delay <= 0 or not select.select([0], [], [], delay)[0]:
                if expired:
                    raise RuntimeError("Windows input bridge stopped responding.")
                expire()
                self.expired()
                expired = True
                continue
            chunk = os.read(0, 512)
            if not chunk or len(data) + len(chunk) > 512:
                raise RuntimeError("Input bridge closed or invalid.")
            data += chunk
        reply = json.loads(data)
        if reply == "exit":
            raise EOFError
        now = time.monotonic()
        pad, edge, age = self.parse(reply, now, now-then)
        return None if expired else pad, edge, age


def telemetry(q, grip, limits, step, pad, age, arm, jog):
    return dict(q=q, grip=grip, limits=limits, points=points(q), rotation=flange_rotation(q),
                state=step.state, note=step.note, mode=jog.mode if jog else "Joints",
                speed=jog.speed if jog else None, pad=pad is not None,
                held=bool(pad and pad.held), precision=bool(pad and pad.precision),
                age=round(age*1000, 1) if pad else None,
                can_age=round(arm.age*1000, 1) if arm else None)


def inspection(bus, arm):
    """Provide the same blocking reasons as live setup, without creating a writer."""
    from hardware import preflight
    firmware, _, levels = bus.profile()
    try:
        preflight(bus, arm)
        state = "CHECKED"
        note = "Electronic checks passed. Close this panel before launching Live Control. Verify clearances separately."
    except (ValueError, RuntimeError) as error:
        state, note = "BLOCKED", str(error)
    view = telemetry(arm.q, arm.grip, bus.limits(), Step(state, note), None, 0, arm, None)
    view.update(firmware=firmware, levels=levels, control=arm.mode, drives=arm.drivers.count(64),
                aligned=max(map(abs, arm.q)) <= .2)
    return view


def loop(kind, bus):
    monitor = kind in ("monitor", "inspect")
    link = Link()
    session = arm = view = None
    q, grip, limits = SIM_START, 48., BENCH
    jog = None
    if kind == "live":
        from hardware import Session
        session = Session(bus, bus.query())
        limits, jog = session.limits, session.jog
    elif kind == "inspect":
        bus.query()
    elif monitor:
        bus.listen(.5)
    else:
        jog = Jog(limits, sim=True)

    def expire():
        if session:
            bus.drain()
            session.input_lost(bus.snapshot(time.time()))
        else:
            jog.hold(q, grip, "")
            jog.active = jog.ready = False

    last = time.monotonic() - PERIOD
    next_view = 0.
    try:
        while True:
            start = time.monotonic()
            if monitor:
                if select.select([0], [], [], 0)[0]:
                    break
                pad, age = None, 0.
            else:
                pad, released, age = link.read(view, expire)
                view = None
            received = time.monotonic()
            if bus:
                bus.drain()
                arm = bus.snapshot(time.time())
                q, grip = arm.q, arm.grip
            now = time.monotonic()
            dt, last = now-last, now
            if monitor:
                step = Step("MONITOR", arm.describe())
                if bus.other or bus.fault:
                    step = Step("WARNING", bus.other or bus.fault)
            else:
                age += now - received
                if not 0 < dt <= .30:
                    raise RuntimeError("Control loop interrupted. Restart with controls released.")
                if pad is not None and pad.stop:
                    break
                if age >= LEASE or dt >= LEASE or now-start >= LEASE:
                    link.expired()
                    pad = None
                if pad is None:
                    expire()
                    step = Step("HOLD", "Input gap. Center controls and release L1. Wait for READY or LOCKED, then press again.")
                elif session:
                    step = session.tick(pad, arm, dt, now, released, age)
                else:
                    step = jog.tick(pad, q, grip, dt, released=released)
                    q = step.q if step.q is not None else q
                    grip = step.width if step.width is not None else grip
            if now >= next_view:
                if session and not session.grip_enabled:
                    grip = None
                view = (inspection(bus, arm) if kind == "inspect" else
                        telemetry(q, grip, limits, step, pad, age, arm, jog))
                if monitor:
                    emit({"view": view})
                next_view = now + .039
            time.sleep(max(0., (PERIOD if not monitor else .05) - (time.monotonic()-start)))
    finally:
        if session:
            session.stop()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("kind", choices=("sim", "monitor", "inspect", "live"))
    kind = parser.parse_args().kind
    bus = lock = None
    if kind == "live":
        if not select.select([0], [], [], 5)[0] or os.read(0, 64).strip() != b"CONFIRMED-PIPER-X":
            raise RuntimeError("Use the supervised Windows launcher.")
        lock = (Path.home() / ".piper-x-jog.lock").open("a")
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError("Another live session is open.")
    try:
        if kind != "sim":
            bus = Bus()
        loop(kind, bus)
    finally:
        if bus:
            bus.sock.close()
        if lock:
            lock.close()


if __name__ == "__main__":
    try:
        main()
    except (EOFError, KeyboardInterrupt):
        pass
    except Exception as exc:
        emit({"error": str(exc) or type(exc).__name__})
        sys.exit(1)
