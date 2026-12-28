"""Wired DualShock 4 mapping and bounded 6-axis continuous jogging. No I/O."""
from dataclasses import dataclass
from math import copysign, isfinite

HAT = ((0, -1), (1, -1), (1, 0), (1, 1), (0, 1),
       (-1, 1), (-1, 0), (-1, -1), (0, 0))
SPEEDS = (2, 5, 10)
LEAD = .40  # degrees per joint
ZERO = (0.,) * 6


def clamp(v, lo, hi):
    return min(hi, max(lo, v))


def axis(byte):
    raw = (byte - 128) / (127 if byte > 128 else 128)
    v = max(0., (abs(raw) - .13) / .87)
    return copysign(.45 * v + .55 * v * v, raw)


@dataclass(frozen=True)
class Pad:
    axes: tuple = ZERO
    close: float = 0.
    open: float = 0.
    held: bool = False
    precision: bool = False
    options: bool = False
    square: bool = False
    faster: bool = False
    slower: bool = False
    stop: bool = False
    circle: bool = False

    @classmethod
    def parse(cls, r):
        if len(r) != 64 or r[0] != 1 or r[5] & 15 > 8:
            raise ValueError("Expected a wired DS4 USB report. Check the controller and cable.")
        lx, ly, rx, ry = map(axis, r[1:5])
        dx, dy = HAT[r[5] & 15]
        # Positive directions match the previous joint launcher.
        a = (-lx, -ly, ry, dx, dy, rx)
        trigger = lambda b: max(0., (b - 20) / 235)
        return cls(a, trigger(r[8]), trigger(r[9]), bool(r[6] & 1),
                   bool(r[6] & 2), bool(r[6] & 32), bool(r[5] & 16),
                   bool(r[5] & 128), bool(r[5] & 32), bool(r[7] & 1),
                   bool(r[5] & 64))

    def neutral(self):
        return not (any(self.axes) or self.close or self.open)

    def buttons(self):
        return self.faster or self.slower or self.square or self.circle


@dataclass
class Step:
    state: str
    note: str
    q: tuple | None = None
    width: float | None = None


def validate(q, limits):
    if len(q) != 6 or len(limits) != 6:
        raise ValueError("Need all six joint angles and limits.")
    for i, (v, (lo, hi)) in enumerate(zip(q, limits), 1):
        if not isfinite(v) or not lo <= v <= hi:
            raise ValueError(f"J{i} {v:.3f} outside {lo} to {hi} deg. Check alignment. No automatic correction.")


class Jog:
    def __init__(self, limits, *, sim=False):
        self.limits = limits
        self.sim = sim
        self.mode = "Joints"
        self.speed_index = 1 if sim else 0
        self.ready = self.active = False
        self.prev = Pad()
        self.target = None
        self.rate = ZERO
        self.stuck = [0.] * 6
        self.progress = [0.] * 6
        self.gripping = False

    @property
    def speed(self):
        return SPEEDS[self.speed_index]

    def hold(self, q, grip, note):
        """One measured hold only if a jog actually issued a target."""
        step = Step("HOLD", note, q if self.target is not None else None,
                    grip if self.gripping else None)
        self.target = None
        self.gripping = False
        self.stuck = [0.] * 6
        self.rate = ZERO
        return step

    def tick(self, pad, q, grip, dt, *, released=False):
        validate(q, self.limits)
        if len(pad.axes) != 6 or not all(isfinite(a) and abs(a) <= 1 for a in pad.axes):
            raise ValueError("Invalid input axes.")
        if not all(0 <= a <= 1 for a in (pad.open, pad.close)) or not 0 < dt <= .08:
            raise ValueError("Invalid triggers or expired control interval.")
        if grip is not None and not 0 <= grip <= 100:
            raise ValueError("Invalid gripper gap.")
        if pad.stop:
            raise RuntimeError("PS pressed. Session ended.")
        old = self.prev
        self.prev = pad
        if self.target is not None and max(abs(v-t) for v, t in zip(q, self.target)) > .85:
            raise RuntimeError("Joint tracking error. Check motion and load.")
        if not pad.held or pad.options or released:
            self.active = False
            centered = pad.neutral() and not pad.held and not pad.options
            self.ready = centered and not pad.buttons()
            result = self.hold(q, grip, "Release L1 and center sticks, triggers and D-pad.")
            if centered:
                result.state = "READY"
                result.note = "Hold L1, then move one or more axes. Release L1 to hold."
                if pad.square and not old.square:
                    if self.sim:
                        self.mode = "Tool" if self.mode == "Joints" else "Joints"
                    else:
                        result.note = "Tool mode requires verified geometry. Live control uses joints."
                if pad.faster != pad.slower:
                    change = int(pad.faster and not old.faster) - int(pad.slower and not old.slower)
                    self.speed_index = clamp(self.speed_index + change, 0, len(SPEEDS)-1)
            return result

        if not self.active:
            self.active = self.ready and pad.neutral() and not pad.buttons() and not old.held
            self.ready = False
            if not self.active:
                return self.hold(q, grip, "Center all controls, release L1, then press L1 again.")

        scale = .2 if pad.precision else 1.
        cap = self.speed * scale
        a = pad.axes
        if self.mode == "Tool":
            from kinematics import solve
            # Base-frame XYZ and roll/pitch/yaw rates at the flange.
            twist = [4*a[1], 4*a[0], -4*a[2], a[3], a[4], a[5]]
            desired = solve(q, [cap*x for x in twist], self.limits, cap)
        else:
            desired = [cap*x for x in a]

        notes = []
        sent = None
        if any(desired):
            rates, goals, blocked = [], [], []
            for i, (want, prev, actual, (lo, hi)) in enumerate(zip(desired, self.rate, q, self.limits)):
                if not want and not prev and self.target is not None:
                    frozen = self.target[i]
                    if abs(frozen-actual) > LEAD + 1e-9:
                        raise RuntimeError(f"J{i+1} drifted while stationary.")
                    self.stuck[i] = 0.
                    goals.append(frozen)
                    rates.append(0.)
                    continue
                # Start from the measurement on a reversal. Never bank unexecuted moves.
                base = actual if self.target is None or want * prev <= 0 else self.target[i]
                if want * prev < 0:
                    prev = 0.
                ramp = 4 * cap * dt
                velocity = clamp(want, prev - ramp, prev + ramp) if want else 0.
                velocity = clamp(velocity, -cap, cap)
                # A small braking zone removes abrupt steps at either end.
                velocity = clamp(velocity, -max(0., base-lo)*8, max(0., hi-base)*8)
                if want and abs(velocity) < .005 and min(base-lo, hi-base) < .002:
                    blocked.append(f"J{i+1}")
                    velocity = 0.
                goal = clamp(base + velocity*min(.025, dt), lo, hi)
                lead = goal - actual
                # Saturation is normal for a slow but advancing drive. Only treat
                # sustained lack of progress as a stall, never extend the lead.
                if abs(lead) < LEAD-.001 or not velocity:
                    self.stuck[i] = 0.
                else:
                    if not self.stuck[i]:
                        self.progress[i] = actual
                    self.stuck[i] += dt
                    if self.stuck[i] >= .65:
                        if (actual-self.progress[i])*copysign(1., lead) < .12:
                            raise RuntimeError(f"J{i+1} failed to follow. Inspect load, drive and clearance.")
                        self.stuck[i] = 0.
                goals.append(actual + clamp(lead, -LEAD, LEAD))
                rates.append(velocity)
            if blocked:
                notes.append("At limit: " + ", ".join(blocked) + ". Other axes available.")
            self.rate = tuple(rates)
            sent = self.target = tuple(clamp(v, *lim) for v, lim in zip(goals, self.limits))
            validate(sent, self.limits)
        else:
            if self.target is not None:
                sent = q
            self.rate, self.target, self.stuck = ZERO, None, [0.] * 6
            if any(a):
                notes.append("Direction unavailable. Adjust posture in Joints mode.")

        width = None
        moving_grip = grip is not None and bool(pad.open) != bool(pad.close)
        if moving_grip:
            width = clamp(grip + (pad.open-pad.close)*scale*min(dt,.025)*10, 0., 100.)
        elif self.gripping:
            width = grip
        if grip is None and (pad.open or pad.close):
            notes.append("Gripper locked. Check width and calibration.")
        if pad.open and pad.close:
            notes.append("Release both triggers.")
        self.gripping = moving_grip
        moving = any(self.rate) or moving_grip
        return Step("ACTIVE" if moving else "ARMED",
                    " ".join(notes) or ("Release L1 to hold." if moving else "L1 held. Move sticks or D-pad when ready."),
                    sent, width)
