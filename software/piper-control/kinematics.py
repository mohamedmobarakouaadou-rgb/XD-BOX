"""PiPER-X flange kinematics in the robot base frame for simulation.

Geometry from agilexrobotics/agx_arm_urdf 680fa925, piper_x/urdf/
piper_x_description.urdf. Angles in degrees, lengths in mm. No collision model.
This end frame is link6, distinct from the gripper fingers and CAN end pose.
"""

import math

import numpy as np


def _rpy(roll, pitch, yaw):
    """URDF fixed-axis roll, pitch, yaw in radians."""
    cr, cp, cy = map(math.cos, (roll, pitch, yaw))
    sr, sp, sy = map(math.sin, (roll, pitch, yaw))
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
            @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


# Each joint rotates about local +Z after its fixed parent-to-joint transform.
_OFFSET = np.array([[0, 0, 123], [0, 0, 0], [285.03, 0, 0],
                    [273.64, 0, 0], [74.66, 0, 0], [0, -35, 0]])
_FRAME = (
    _rpy(0, 0, 3.1415926),
    _rpy(-1.5707963, -3.005806, -3.1415926),
    _rpy(0, 0, 2.8380798),
    _rpy(0, 0, 0.0806342),
    _rpy(-1.5707963, 1.5707963, 0),
    _rpy(1.5707963, 0, 0),
)

_RADIUS = 140.0  # Weight angular error as tangential velocity at 140 mm.
_DAMPING = 8.0   # mm/rad, regularizes the inverse even with a straight elbow.
_BRAKE_TIME = 0.25  # s, taper outward speed as a joint approaches its limit.


def _finite(values, shape, name):
    x = np.asarray(values, dtype=float)
    if x.shape != shape or not np.isfinite(x).all():
        raise ValueError(f"{name} must be finite with shape {shape}")
    return x


def _chain(q):
    theta = np.radians(_finite(q, (6,), "q"))
    xyz = np.zeros((7, 3))
    axes = np.empty((6, 3))
    rotation = np.eye(3)
    for i, (c, s) in enumerate(zip(np.cos(theta), np.sin(theta))):
        xyz[i + 1] = xyz[i] + rotation @ _OFFSET[i]
        rotation = rotation @ _FRAME[i]
        axes[i] = rotation[:, 2]
        rotation = rotation @ ((c, -s, 0), (s, c, 0), (0, 0, 1))
    return xyz, axes, rotation


def points(q):
    """Return base and J1 through J6 origins in mm. J6 is the flange."""
    return _chain(q)[0].tolist()


def flange_rotation(q):
    """Return a 3×3 matrix whose columns are the flange axes in base coordinates."""
    return _chain(q)[2].tolist()


def finger_origins(q, opening_mm):
    """Nominal gripper joint origins from the PiPER-X gripper Xacro, in mm.

    For rendering only. Physical stroke and pad contact points need calibration.
    """
    gap = _finite(opening_mm, (), "opening_mm").item()
    if not 0 <= gap <= 100:
        raise ValueError("Gripper gap outside Xacro range")
    xyz, _, rotation = _chain(q)
    # Gripper base is 4.5 mm ahead and yawed +90°, fingers a further 138 mm.
    center = xyz[-1] + rotation[:, 2] * 142.5
    offset = rotation[:, 0] * (gap / 2)
    return [(center + offset).tolist(), (center - offset).tolist()]


def solve(q, twist, limits, cap):
    """Map [vx, vy, vz, wx, wy, wz] (mm/s, deg/s) to six joint rates (deg/s).

    Uses the current pose only. A constrained direction can slow down or stop.
    The caller still needs to bound the integrated target and check feedback.
    """
    q = _finite(q, (6,), "q")
    request = _finite(twist, (6,), "twist").copy()
    bounds = _finite(limits, (6, 2), "limits")
    cap = _finite(cap, (), "cap").item()
    if cap <= 0 or np.any(bounds[:, 0] >= bounds[:, 1]):
        raise ValueError("Expected positive cap and increasing joint limits")
    if not request.any():
        return [0.0] * 6

    xyz, axes, _ = _chain(q)
    linear = np.cross(axes, xyz[-1] - xyz[1:])
    jac = np.vstack((linear.T, _RADIUS * axes.T))
    request[3:] = _RADIUS * np.radians(request[3:])

    # Freeze the most constrained rate, then redistribute the remaining
    # velocity across free joints. No outward motion at or beyond a limit.
    low = np.radians(np.minimum(bounds[:, 0] - q, 0.0) / _BRAKE_TIME)
    high = np.radians(np.maximum(bounds[:, 1] - q, 0.0) / _BRAKE_TIME)
    rate = np.zeros(6)
    free = np.ones(6, dtype=bool)
    for iteration in range(6):
        cols = jac[:, free]
        residual = request - jac[:, ~free] @ rate[~free]
        system = cols.T @ cols + _DAMPING ** 2 * np.eye(free.sum())
        rate[free] = np.linalg.solve(system, cols.T @ residual)
        # Apply the speed cap before judging if the user could hit a limit.
        # Otherwise slow mode can change direction unnecessarily near a bound.
        if iteration == 0:
            peak = float(np.abs(rate).max())
            if peak > math.radians(cap):
                scale = math.radians(cap) / peak
                request *= scale
                rate *= scale
        clipped = np.clip(rate, low, high)
        error = np.abs(rate - clipped)
        if not error.any():
            break
        worst = int(error.argmax())
        free[worst] = False
        rate[worst] = clipped[worst]

    if not np.isfinite(rate).all():
        raise ValueError("Nonfinite joint velocity")
    # Attenuate poorly aligned motion near unreachable directions. Full speed
    # below ~30 degrees of error, zero above 60 in the weighted twist space.
    achieved = jac @ rate
    norm = np.linalg.norm(achieved) * np.linalg.norm(request)
    if norm < 1e-12:
        return [0.0] * 6
    alignment = float(achieved @ request / norm)
    rates = np.degrees(rate)
    # Redistributing residual velocity can tighten the cap a second time.
    rates *= cap / max(cap, float(np.abs(rates).max()))
    rates *= np.clip((alignment - 0.5) / 0.37, 0.0, 1.0)
    return np.clip(rates, -cap, cap).tolist()
