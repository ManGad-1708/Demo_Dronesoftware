"""Frame conventions and conversions (BUILD_PLAN task 2.4).

The core uses world ENU (x east, y north, z up) and body FLU (x forward, y left,
z up). PX4 uses world NED (x north, y east, z down) and body FRD (x forward,
y right, z down). This is the only module that converts between them; the PX4
flight-interface backend calls it and nothing else does.

Quaternions are [w, x, y, z] (PX4 and MuJoCo order), rotating body -> world.
"""
from __future__ import annotations

import math

import numpy as np

# world: NED = T_WORLD @ ENU (an involution: T_WORLD @ T_WORLD = I)
T_WORLD = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
# body: FRD = T_BODY @ FLU (also an involution)
T_BODY = np.diag([1.0, -1.0, -1.0])


def enu_to_ned(v) -> np.ndarray:
    return T_WORLD @ np.asarray(v, float)


ned_to_enu = enu_to_ned


def flu_to_frd(v) -> np.ndarray:
    return T_BODY @ np.asarray(v, float)


frd_to_flu = flu_to_frd


def rot_enu_flu_to_ned_frd(R_enu_flu: np.ndarray) -> np.ndarray:
    """Body->world rotation re-expressed in NED/FRD."""
    return T_WORLD @ R_enu_flu @ T_BODY


rot_ned_frd_to_enu_flu = rot_enu_flu_to_ned_frd   # same expression: both T are involutions


def yaw_enu_to_ned(yaw_enu: float) -> float:
    """ENU yaw (from east, CCW) -> NED yaw (from north, CW)."""
    return _wrap(math.pi / 2.0 - yaw_enu)


yaw_ned_to_enu = yaw_enu_to_ned


def quat_to_rot(q) -> np.ndarray:
    w, x, y, z = (float(c) for c in q)
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def rot_to_quat(R: np.ndarray) -> np.ndarray:
    """Rotation matrix -> unit quaternion [w, x, y, z] with w >= 0."""
    tr = float(np.trace(R))
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    q /= np.linalg.norm(q)
    return q if q[0] >= 0 else -q


def quat_enu_flu_to_ned_frd(q_enu_flu) -> np.ndarray:
    return rot_to_quat(rot_enu_flu_to_ned_frd(quat_to_rot(q_enu_flu)))


quat_ned_frd_to_enu_flu = quat_enu_flu_to_ned_frd


def ctbr_flu_to_px4(thrust_norm: float, rates_flu) -> tuple[np.ndarray, np.ndarray]:
    """Core CTBR -> PX4 VehicleRatesSetpoint fields (roll/pitch/yaw rates FRD,
    thrust_body FRD: thrust points along -z)."""
    rates_frd = flu_to_frd(rates_flu)
    return rates_frd, np.array([0.0, 0.0, -float(thrust_norm)])


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi
