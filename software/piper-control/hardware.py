"""The sole motion writer. Use only with an attended, commissioned PiPER-X."""
import struct
import time

from controls import Jog, Step, LEAD, validate
from feedback import FRAME, DRIVERS, STATUS, ANGLES
from return_path import AttendedMove

STANDBY = b"\x00\x01" + bytes(6)
ENABLE = b"\x07\x02" + bytes(6)
MOVE_J = b"\x01\x01\x0a" + bytes(5)  # 10% firmware setting, standard position mode


def gripper_ok(pose, stroke):
    return (stroke == 100 and pose.grip is not None and 0 <= pose.grip <= stroke
            and pose.grip_flags == 0xc0)


def preflight(feed, pose):
    feed.check()
    firmware, _, levels = feed.profile()
    if firmware != "S-V1.9-0":
        raise RuntimeError(f"Unsupported firmware {firmware}. Expected S-V1.9-0.")
    if len(levels) != 6 or not all(1 <= level <= 8 for level in levels):
        raise RuntimeError("Collision detection is off or unverified. Review all six levels in ArmRobotUA. No motion sent.")
    limits = feed.limits()
    validate(pose.q, limits)
    check_start(pose)
    return limits


def check_start(p):
    s = p.status
    if s[0] not in (0, 1, 2) or s[1] or s[3] not in (0, 2) or s[4] or any(s[6:]):
        raise RuntimeError(f"Expected stopped, healthy arm. Status {s.hex(' ')}.")
    if s[0] == 2 and (s[3] != 2 or max(map(abs, p.q)) > .2):
        raise RuntimeError("Teaching mode. Verify physical zero, recording ended and indicator off before switching.")
    if s[0] == 1 and s[2] != 1:
        raise RuntimeError("Unexpected CAN motion mode. Check the arm before selecting MOVE J.")
    if len(p.drivers) != 6 or set(p.drivers) not in ({0}, {64}):
        raise RuntimeError("Drive fault or partial enable. Check all six motors.")


def packets(step, p, limits, grip_enabled):
    """Validate the entire target before encoding the first frame."""
    frames = []
    if step.q is not None:
        validate(p.q, limits)
        validate(step.q, limits)
        millideg = tuple(round(v*1000) for v in step.q)
        validate([v / 1000 for v in millideg], limits)
        if any(abs(v/1000-actual) > LEAD + .00051 for v, actual in zip(millideg, p.q)):
            raise RuntimeError("Command lead too large.")
        for i in range(3):
            frames.append((0x155+i, struct.pack(">ii", *millideg[2*i:2*i+2])))
    if step.width is not None:
        if not grip_enabled or not gripper_ok(p, 100) or not 0 <= step.width <= 100:
            raise RuntimeError("Unverified gripper or invalid width.")
        if abs(step.width-p.grip) > .251:
            raise RuntimeError("Gripper target too far from measurement.")
        frames.append((0x159, struct.pack(">iHBB", round(step.width*1000), 200, 1, 0)))
    return frames


class Session:
    """Manual enable sequence, then hold-to-run. A fault ends this process."""
    def __init__(self, bus, initial):
        self.bus = bus
        self.limits = preflight(bus, initial)
        self.jog = Jog(self.limits)
        self.start_mode = initial.status[0]
        self.anchor = initial.q
        self.stage = "LOCKED"
        self.released = False
        self.since = None
        self.grip_enabled = gripper_ok(initial, bus.profile()[1])
        self.sent = None
        self.last = None
        self.joint_pending = self.grip_pending = False
        self.deadline = None
        self.action = None
        self.wait_release = True
        self.parked = False

    def send(self, frames):
        if frames and self.deadline is not None and time.monotonic() >= self.deadline:
            raise RuntimeError("Expired input or CAN feedback before write.")
        for n, data in frames:
            if self.bus.sock.send(FRAME.pack(n, 8, data)) != FRAME.size:
                raise RuntimeError("Short CAN write. Check hardware.")

    def transition(self, name, frames, now):
        self.send(frames)
        self.stage, self.sent, self.since = name, time.time(), now

    def setup(self, pad, p, now, interrupted):
        combo = pad.options and pad.held and pad.neutral() and not pad.buttons() and not interrupted
        if max(abs(a-b) for a, b in zip(self.anchor, p.q)) > .2:
            raise RuntimeError("Arm moved during startup. Inspect the arm.")
        if self.stage == "LOCKED":
            check_start(p)
            if p.status[0] != self.start_mode:
                raise RuntimeError("Unexpected mode change before startup.")
            if not combo:
                if self.since is not None or interrupted or not pad.neutral() or pad.buttons():
                    self.released = False
                self.since = None
                if pad.neutral() and not pad.held and not pad.options and not pad.buttons():
                    self.released = True
                return Step("LOCKED", "Release all controls. Verify clearance, wrist light off and stop access. Hold Options + L1 for 1.5 s.")
            if not self.released:
                return Step("LOCKED", "Release L1 and Options and center the controls first.")
            if self.since is None:
                self.since = now
            if now-self.since < 1.5:
                return Step("LOCKED", "Hold Options + L1 to request motor enable and CAN control. Release to cancel.")
            if p.status[0] == 2:
                self.transition("STANDBY", [(0x151, STANDBY)], now)
                return Step("SETUP", "Keep holding. Checking standby.")
        elif self.stage == "RELEASE":
            self.running_check(p)
            if pad.neutral() and not pad.held and not pad.options and not pad.buttons():
                self.stage = "RUN"
                self.wait_release = False
                self.grip_enabled = gripper_ok(p, self.bus.profile()[1])
                return self.jog.tick(pad, p.q, None, .02)
            return Step("HOLD", "Release Options and L1. Hold L1 again before moving.")
        else:
            if not combo or now-self.since > 1.2:
                raise RuntimeError("Setup interrupted or timed out. Check the arm. Motors may be enabled.")
            if self.stage == "STANDBY":
                if p.status[0] not in (2, 0):
                    raise RuntimeError("Unexpected mode entering standby.")
                if (p.status[0] != 0 or
                        min(self.bus.stamps[n] for n in (STATUS, *ANGLES, *DRIVERS)) <= self.sent):
                    return Step("SETUP", "Checking standby. Keep holding.")
                check_start(p)
            elif self.stage == "ENABLE":
                if p.status[0] not in (0, 1) or p.status[4]:
                    raise RuntimeError("Unexpected mode or motion during enable.")
                if not all(v == 64 for v in p.drivers) or min(self.bus.stamps[n] for n in DRIVERS) <= self.sent:
                    return Step("SETUP", "Keep holding. Checking all six drives.")
            elif self.stage == "CAN":
                if p.status[0] not in (0, 1) or set(p.drivers) != {64}:
                    raise RuntimeError("Lost mode or drive during setup.")
                if (p.status[0] == 1 and p.status[2] == 1 and not p.status[4]
                        and min(self.bus.stamps[n] for n in (STATUS, *ANGLES, *DRIVERS)) > self.sent):
                    self.bus.running = True
                    self.stage = "RELEASE"
                return Step("SETUP", "Release Options and L1." if self.stage == "RELEASE" else "Keep holding. Checking MOVE J.")
        if set(p.drivers) == {0}:
            self.transition("ENABLE", [(0x471, ENABLE)], now)
        else:
            check_start(p)
            hold = packets(Step("HOLD", "", p.q), p, self.limits, False)
            self.transition("CAN", [(0x151, MOVE_J), *hold], now)
            self.last = p.q
        return Step("SETUP", "Keep holding Options + L1. Verifying feedback.")

    def running_check(self, p):
        self.bus.check()
        s = p.status
        if s[:3] != b"\x01\x00\x01" or s[3] not in (0, 2) or any(s[6:]) or p.drivers != (64,)*6:
            raise RuntimeError("Lost MOVE J mode or drive health.")
        validate(p.q, self.limits)
        if self.last and max(abs(v-t) for v, t in zip(p.q, self.last)) > .85:
            raise RuntimeError("Unexpected motion. Check load and drives.")

    def manual_or_attended(self, pad, p, dt, interrupted):
        # Starting a test or ending a session is deliberate. A normal stop,
        # application exit or data gap never selects either motion.
        if self.parked:
            if max(map(abs, p.q)) > .2 or p.status[4]:
                raise RuntimeError("Arm moved after parking. Check drives.")
            return Step("PARKED", "Six joints within 0.2° of zero. Jog locked. Close the session. Motors may stay powered.")
        if self.action:
            if interrupted or not self.action.chord(pad):
                self.action = None
                self.wait_release = True
                self.jog.active = self.jog.ready = False
                return Step("HOLD", "Cancelled. Release both buttons and center all inputs.",
                            p.q if self.joint_pending else None)
        elif self.wait_release:
            if pad.held or pad.options or pad.buttons() or not pad.neutral():
                return Step("HOLD", "Release L1 and all buttons. Center sticks, triggers and D-pad.")
            self.wait_release = False
        elif pad.circle or pad.square:
            # Never switch straight from a moving jog into a scripted move.
            if (self.joint_pending or self.grip_pending or p.status[4] or interrupted
                    or not pad.neutral() or pad.options or pad.square == pad.circle
                    or pad.faster or pad.slower or pad.precision):
                self.wait_release = True
                self.jog.active = self.jog.ready = False
                return self.jog.hold(p.q, p.grip if self.grip_enabled else None,
                                     "First stop and release all controls. Confirm the full path is clear.")
            if pad.square and max(map(abs, p.q)) > .2:
                self.wait_release = True
                return Step("HOLD", "J1 test is available only at zero. Release controls to resume jogging.")
            if not pad.held:
                return Step("HOLD", "Verify path is clear, then hold L1 as well. Release either button to cancel.")
            if not (self.jog.ready or self.jog.active):
                self.wait_release = True
                return Step("HOLD", "Release all controls before starting a supervised move.")
            self.jog.ready = self.jog.active = False
            self.action = AttendedMove("home" if pad.circle else "test", p.q, self.limits)

        if self.action:
            sample = min(self.bus.stamps[n] for n in (STATUS, *ANGLES))
            step = self.action.tick(p, dt, sample)
            if self.action.done:
                self.parked = self.action.kind == "home"
                self.action = None
                self.wait_release = True
            return step
        return self.jog.tick(pad, p.q, p.grip if self.grip_enabled else None, dt, released=interrupted)

    def tick(self, pad, p, dt, now, interrupted, age=0.):
        self.bus.check()
        self.deadline = now + min(.015, .080 - age, .080 - p.age)
        levels = self.bus.profile()[2]
        if len(levels) != 6 or not all(1 <= level <= 8 for level in levels) or self.bus.limits() != self.limits:
            raise RuntimeError("Protection settings or travel limits changed.")
        validate(p.q, self.limits)
        if pad.stop:
            raise RuntimeError("PS pressed. Session ended.")
        if self.stage != "RUN":
            return self.setup(pad, p, now, interrupted)
        self.running_check(p)
        if not gripper_ok(p, self.bus.profile()[1]):
            if self.jog.gripping:
                raise RuntimeError("Gripper feedback lost.")
            self.grip_enabled = False
        result = self.manual_or_attended(pad, p, dt, interrupted)
        frames = packets(result, p, self.limits, self.grip_enabled)
        if time.monotonic() - now > .015:
            raise RuntimeError("Expired control cycle.")
        # Track pending motion independently of Jog, which consumes the hold
        # edge while preparing the frames, before a write can fail.
        requested = (self.jog.target is not None or
                     self.action is not None and (self.joint_pending or result.q is not None))
        self.joint_pending |= requested
        self.grip_pending |= self.jog.gripping
        self.send(frames)
        self.joint_pending = requested
        self.grip_pending = self.jog.gripping
        if result.q is not None:
            self.last = result.q
        return result

    def input_lost(self, p):
        """Hold once on expired HID data. Never resume on a held button."""
        if self.stage == "LOCKED":
            self.released = False
            self.since = None
            return
        if self.stage != "RUN":
            raise RuntimeError("Controller stale during setup. Inspect the arm.")
        self.running_check(p)
        self.stop()
        self.action = None
        self.wait_release = True
        self.jog.hold(p.q, None, "")
        self.jog.active = self.jog.ready = False

    def stop(self):
        # Do not try to override a drive fault, stale feedback or another writer.
        if self.stage == "RUN" and (self.joint_pending or self.grip_pending):
            self.bus.drain()
            p = self.bus.snapshot(time.time())
            self.running_check(p)
            self.deadline = time.monotonic() + min(.015, .080 - p.age)
            width = p.grip if self.grip_pending and self.grip_enabled and gripper_ok(p, 100) else None
            hold = Step("HOLD", "Exit hold", p.q if self.joint_pending else None, width)
            self.send(packets(hold, p, self.limits, self.grip_enabled))
            if self.joint_pending:
                self.last = p.q
            self.joint_pending = self.grip_pending = False
