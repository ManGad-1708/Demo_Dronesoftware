import math

import numpy as np
import pytest

from sar_autonomy.control import rot_from_rpy
from sar_autonomy.frames import (
    ctbr_flu_to_px4,
    enu_to_ned,
    flu_to_frd,
    frd_to_flu,
    ned_to_enu,
    quat_enu_flu_to_ned_frd,
    quat_ned_frd_to_enu_flu,
    quat_to_rot,
    rot_enu_flu_to_ned_frd,
    rot_ned_frd_to_enu_flu,
    rot_to_quat,
    yaw_enu_to_ned,
    yaw_ned_to_enu,
)

RNG = np.random.default_rng(0)


def _rand_rot():
    return rot_from_rpy(*RNG.uniform(-math.pi, math.pi, 3))


def test_vector_round_trips_and_axes():
    v = RNG.normal(size=3)
    assert np.allclose(ned_to_enu(enu_to_ned(v)), v) and np.allclose(frd_to_flu(flu_to_frd(v)), v)
    assert np.allclose(enu_to_ned([1, 0, 0]), [0, 1, 0])     # east  -> NED y
    assert np.allclose(enu_to_ned([0, 1, 0]), [1, 0, 0])     # north -> NED x
    assert np.allclose(enu_to_ned([0, 0, 1]), [0, 0, -1])    # up    -> -down
    assert np.allclose(flu_to_frd([0, 1, 0]), [0, -1, 0])    # left  -> -right


def test_rotation_conversion_is_consistent():
    for _ in range(20):
        R = _rand_rot()
        Rn = rot_enu_flu_to_ned_frd(R)
        assert np.allclose(Rn.T @ Rn, np.eye(3)) and np.linalg.det(Rn) == pytest.approx(1.0)
        assert np.allclose(rot_ned_frd_to_enu_flu(Rn), R)
        b = RNG.normal(size=3)                        # a body vector maps to the same world vector
        assert np.allclose(ned_to_enu(Rn @ flu_to_frd(b)), R @ b)


def test_quaternions():
    for _ in range(20):
        R = _rand_rot()
        q = rot_to_quat(R)
        assert np.allclose(quat_to_rot(q), R) and q[0] >= 0
        qn = quat_enu_flu_to_ned_frd(q)
        assert np.allclose(quat_to_rot(qn), rot_enu_flu_to_ned_frd(R))
        assert np.allclose(quat_ned_frd_to_enu_flu(qn), q)


def test_yaw_and_level_attitude():
    for yaw in np.linspace(-3, 3, 13):
        assert yaw_ned_to_enu(yaw_enu_to_ned(yaw)) == pytest.approx(yaw)
        R = rot_from_rpy(0, 0, yaw)                   # level, heading `yaw` in ENU
        Rn = rot_enu_flu_to_ned_frd(R)
        assert math.atan2(Rn[1, 0], Rn[0, 0]) == pytest.approx(yaw_enu_to_ned(yaw))
    assert yaw_enu_to_ned(math.pi / 2) == pytest.approx(0.0)   # facing north


def test_ctbr_to_px4():
    rates, thrust = ctbr_flu_to_px4(0.4, [0.1, 0.2, 0.3])
    assert np.allclose(rates, [0.1, -0.2, -0.3]) and np.allclose(thrust, [0, 0, -0.4])
