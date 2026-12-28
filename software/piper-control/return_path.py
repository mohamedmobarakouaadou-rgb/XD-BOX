"""Attended MOVE J gestures. Produces bounded targets for the existing writer."""
from math import sqrt
from controls import ZERO, Step, validate


def distance(a, b):
    return max(abs(x-y) for x, y in zip(a, b))


class Segment:
    """One synchronized joint-space segment, in degrees and seconds."""
    def __init__(self, start, end, speed, limits):
        validate(start, limits)
        validate(end, limits)
        self.start, self.end = tuple(start), tuple(end)
        self.length = distance(start, end)
        self.limit = speed
        self.speed = self.path = self.age = self.settled = self.lag = 0.
        self.last_sample = None
        self.target = self.start
        self.station = self.length

    def tick(self, measured, reached, dt, sample, tolerance):
        if not 0 < dt < .080:
            raise RuntimeError("Return interval expired.")
        self.age += dt
        error = distance(self.end, measured)
        if distance(measured, self.target) > .32:
            raise RuntimeError("Motion deviated from the requested path.")
        if self.age > 4. + self.length / self.limit * 3.:
            raise RuntimeError("Motion took too long. Check the arm.")
        if self.path >= self.length:
            if error > tolerance or not reached:
                self.settled = 0.
            elif self.last_sample is not None and sample > self.last_sample:
                self.settled += min(.025, dt)
            self.last_sample = sample
            return None, self.settled >= .16

        # Limit position lead even if the drive lags. Do not advance the path
        # while waiting, and never issue a large final jump to zero.
        if self.station-error >= .04:
            self.lag, self.station = 0., error
        else:
            self.lag += dt
            if self.lag > 1.:
                raise RuntimeError("No progress. Check the path and the drives.")
        d = min(dt, .025)
        accel = 3. * self.limit
        self.speed = min(self.limit, self.speed + accel*d, sqrt(2*accel*(self.length-self.path)))
        proposed = min(self.length, self.path + self.speed*d)
        fraction = proposed / self.length
        goal = (self.end if proposed == self.length else
                tuple(a+(b-a)*fraction for a,b in zip(self.start, self.end)))
        if distance(measured, goal) > .18:
            return None, False
        self.path, self.target = proposed, goal
        return goal, False


class AttendedMove:
    """The operator must hold the entire chord, including through settling."""
    def __init__(self, kind, q, limits):
        self.kind = kind
        self.anchor = tuple(q)
        self.limits = limits
        self.elapsed = 0.
        self.segment = None
        self.back = False
        self.done = False

    def chord(self, pad):
        return (pad.held and pad.neutral() and not pad.precision and not pad.options
                and not pad.faster and not pad.slower and not pad.stop
                and pad.square == (self.kind == "test") and pad.circle == (self.kind == "home"))

    def tick(self, pose, dt, sample):
        testing = self.kind == "test"
        q = pose.q
        validate(q, self.limits)
        if self.segment is None:
            if pose.status[4] or distance(q, self.anchor) > .06:
                raise RuntimeError("Arm moved during countdown. Check the arm.")
            self.elapsed += dt
            if self.elapsed < 1.25:
                action = "Test J1 +0.5° and back" if testing else "Return all joints to zero"
                return Step("CONFIRM", f"{action} in {1.25-self.elapsed:.1f} s. Keep the path clear. Release either button to cancel.")
            self.anchor = q
            if testing:
                if distance(q, ZERO) > .2:
                    raise RuntimeError("Test requires the zero pose within 0.2°.")
                end = (q[0]+.5, *q[1:])
                self.segment = Segment(q, end, .5, self.limits)
            else:
                # If already within tolerance, verify at rest without pushing
                # J2/J3 further into the one-sided boundaries.
                end = q if distance(q, ZERO) <= .2 else ZERO
                self.segment = Segment(q, end, 2., self.limits)

        goal, settled = self.segment.tick(q, pose.status[4] == 0, dt, sample, .10 if testing else .2)
        if settled:
            if testing and not self.back:
                self.segment = Segment(q, self.anchor, .5, self.limits)
                self.back = True
                return Step("TEST", "J1 movement measured. Keep holding for the return.")
            if not testing and distance(q, ZERO) > .2:
                raise RuntimeError("Zero position was not confirmed.")
            self.done = True
            if testing:
                return Step("TEST OK", "J1 test and return confirmed. Release both buttons, then use L1 to jog.")
            return Step("PARKED", "All six joints within 0.2° of zero. Session locked. Release the buttons and exit. Motors may stay powered.")
        if testing:
            return Step("TEST", "Hold L1 + Square through the J1 test and return. Release either to stop.", goal)
        return Step("RETURN", f"Hold L1 + Circle to finish. Largest angle {max(map(abs,q)):.2f}°. Release either to stop.", goal)
