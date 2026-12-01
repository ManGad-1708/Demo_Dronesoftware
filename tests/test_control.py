import numpy as np
import pytest
from conftest import make_fi

from sar_autonomy.control import (
    PositionController,
    Reference,
    rot_from_b3_yaw,
    rot_from_rpy,
    tilt_of,
    vee,
)
from sar_autonomy.sim import drone_a, drone_b
from sar_autonomy.vehicle_model import VehicleModel


def test_rotation_helpers():
    R = rot_from_rpy(0.1, -0.2, 0.7)
    assert np.allclose(R.T @ R, np.eye(3))
    Rd = rot_from_b3_yaw(R[:, 2], 0.7)
    assert np.allclose(Rd[:, 2], R[:, 2]) and np.allclose(Rd.T @ Rd, np.eye(3))
    assert np.allclose(vee(R.T @ R - R.T @ R), 0)
    assert tilt_of(rot_from_rpy(0, 0.3, 1.0)) == pytest.approx(0.3)


def _hover(make, use_l1, seconds=10.0):
    fi, sim = make_fi(make(), p0=(0, 0, 2), airborne=True)
    fi.arm()
    ctl = PositionController(VehicleModel(), use_l1=use_l1)   # *default* model
    ref = Reference(p=np.array([0.0, 0.0, 2.0]))
    errs = []
    for k in range(int(seconds / fi.companion_dt)):
        cmd = ctl.compute(fi.get_state(), ref)
        fi.send_ctbr(cmd.u, cmd.rates)
        fi.wait_next_cycle()
        if k * fi.companion_dt >= 5.0:
            errs.append(abs(sim.p[2] - 2.0))
    return max(errs), ctl


@pytest.mark.parametrize("make", [drone_a, drone_b])
def test_hover_hold_default_model_with_l1(make):
    err, _ = _hover(make, use_l1=True)
    assert err < 0.1


def test_l1_estimates_thrust_mismatch():
    af = drone_a()
    _, ctl = _hover(drone_a, use_l1=True)
    # model assumes u_hover = 0.5, truth is ~0.245. At hover (u = u_true) the real
    # acceleration is 0 while the model predicts g (u_true/0.5 - 1): d = g (1 - u_true/0.5)
    expected = 9.81 * (1.0 - af.u_hover / 0.5)
    assert ctl.l1.d_f[2] == pytest.approx(expected, rel=0.1)


def test_without_l1_mismatch_leaves_offset():
    err, _ = _hover(drone_a, use_l1=False)
    assert err > 1.0


def test_attitude_mode_holds_altitude_while_tilted():
    fi, sim = make_fi(drone_b(), p0=(0, 0, 3), airborne=True)
    fi.arm()
    vm = VehicleModel(u_hover=drone_b().u_hover, tilt_limit_deg=30)
    ctl = PositionController(vm)
    for _ in range(150):
        cmd = ctl.attitude_mode(fi.get_state(), roll=0.0, pitch=np.radians(10), yaw=0.0, z_ref=3.0)
        fi.send_ctbr(cmd.u, cmd.rates)
        fi.wait_next_cycle()
    assert tilt_of(sim.R) == pytest.approx(np.radians(10), abs=0.02)
    assert abs(sim.p[2] - 3.0) < 0.3 and sim.v[0] > 1.0
