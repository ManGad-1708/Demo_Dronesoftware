from dataclasses import replace

import numpy as np
from conftest import make_fi

from sar_autonomy.assurance import RuntimeAssurance
from sar_autonomy.control import PositionController, Reference
from sar_autonomy.sim import drone_a
from sar_autonomy.vehicle_model import VehicleModel


def _setup():
    af = drone_a()
    fi, sim = make_fi(af, p0=(0, 0, 2), airborne=True)
    fi.arm()
    vm = VehicleModel(u_hover=af.u_hover, tau_rate=0.04, latency=0.03, drag_k=0.012, tilt_limit_deg=45)
    return fi, sim, PositionController(vm), RuntimeAssurance(v_max=5.0, max_tilt_rad=vm.max_tilt_rad)


def _fly(fi, ctl, ra, ref, steps, corrupt=None):
    for _ in range(steps):
        s = fi.get_state()
        if corrupt:
            s = corrupt(s)
        cmd = ra.select(ctl, s, ref, ctl.compute(s, ref))
        assert cmd.finite()
        fi.send_ctbr(cmd.u, cmd.rates)
        fi.wait_next_cycle()


def test_nominal_flight_does_not_trip():
    fi, _sim, ctl, ra = _setup()
    _fly(fi, ctl, ra, Reference(p=np.array([0, 0, 2.0])), 300)
    assert ra.tripped is None


def test_nan_trips_and_fallback_holds():
    fi, sim, ctl, ra = _setup()
    ref = Reference(p=np.array([0, 0, 2.0]))
    _fly(fi, ctl, ra, ref, 100)
    bad = lambda s: replace(s, v=np.array([np.nan, 0, 0]))
    _fly(fi, ctl, ra, ref, 1, corrupt=bad)
    assert ra.tripped and "NaN" in ra.tripped.reason
    _fly(fi, ctl, ra, ref, 300)            # latched: fallback keeps holding
    assert ra.tripped is not None
    assert np.linalg.norm(sim.p - np.array([0, 0, 2.0])) < 0.2


def test_large_error_trips_after_persistence():
    fi, sim, ctl, ra = _setup()
    jump = Reference(p=np.array([0, 0, 2.0]))
    _fly(fi, ctl, ra, jump, 50)
    far = Reference(p=np.array([10.0, 0, 2.0]))        # reference teleports 10 m away
    _fly(fi, ctl, ra, far, 20)                          # 0.2 s: not yet
    assert ra.tripped is None
    _fly(fi, ctl, ra, far, 20)
    assert ra.tripped and "position error" in ra.tripped.reason
    hold = ra.fallback_reference().p
    _fly(fi, ctl, ra, far, 400)
    assert np.linalg.norm(sim.p - hold) < 0.5           # held where it tripped, not chasing


def test_unhealthy_estimator_and_tilt_trip():
    fi, _sim, ctl, ra = _setup()
    ref = Reference(p=np.array([0, 0, 2.0]))
    _fly(fi, ctl, ra, ref, 1, corrupt=lambda s: replace(s, healthy=False))
    assert "unhealthy" in ra.tripped.reason
    ra.reset()
    tilted = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)   # 90 deg roll
    _fly(fi, ctl, ra, ref, 1, corrupt=lambda s: replace(s, R=tilted))
    assert "tilt" in ra.tripped.reason
