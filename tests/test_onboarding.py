import numpy as np
import pytest
from conftest import ROOT, make_fi

from sar_autonomy.discovery import discover, load_descriptor
from sar_autonomy.onboarding import (
    Onboarding,
    fingerprint,
    first_order_delay_response,
    fit_drag,
    fit_first_order_delay,
    fit_second_order_delay,
    second_order_step,
)
from sar_autonomy.sim import drone_a, drone_b

STEPS = [(0.1, 1.0), (0.35, -2.0), (0.6, 1.0)]
T = np.arange(0.0, 0.95, 0.01)


def test_first_order_fit_recovers_known_tau_and_delay():
    rng = np.random.default_rng(0)
    y = 1.05 * first_order_delay_response(T, STEPS, d=0.035, tau=0.06) + 0.003 * rng.standard_normal(len(T))
    f = fit_first_order_delay(T, y, STEPS)
    assert f["d"] == pytest.approx(0.035, abs=0.005) and f["tau"] == pytest.approx(0.06, rel=0.1)
    assert f["K"] == pytest.approx(1.05, rel=0.03)


def test_second_order_fit_recovers_delay_and_bandwidth():
    rng = np.random.default_rng(1)
    wn, zeta, d = 30.0, 0.7, 0.045
    y = sum(di * second_order_step(T - ti - d, wn, zeta) for ti, di in STEPS) + 0.003 * rng.standard_normal(len(T))
    f = fit_second_order_delay(T, y, STEPS)
    assert f["d"] == pytest.approx(d, abs=0.005)
    assert f["tau"] == pytest.approx(2 * zeta / wn, rel=0.15)
    assert second_order_step(np.array([0.0, 10.0]), wn, 1.3) == pytest.approx([0.0, 1.0], abs=1e-6)


def test_drag_fit_on_synthetic_dash():
    k_true, g, th = 0.02, 9.81, np.radians(15)
    v = np.linspace(1.0, 7.0, 50)
    R = np.array([[[np.cos(th), 0, np.sin(th)], [0, 1, 0], [-np.sin(th), 0, np.cos(th)]]] * len(v))
    ax = g * np.tan(th) - k_true * v * v
    acc = np.c_[ax, np.zeros_like(v), np.zeros_like(v)]
    f = fit_drag(acc, R, np.c_[v, np.zeros_like(v), np.zeros_like(v)])
    assert f["k"] == pytest.approx(k_true, rel=1e-6)


def _onboard(make, desc, **kw):
    af = make()
    fi, sim = make_fi(af, **kw)
    d = load_descriptor(ROOT / "airframes" / desc)
    m = discover(fi, d)
    ob = Onboarding(fi, m, d)
    return af, sim, m, ob.run(), ob


@pytest.mark.parametrize("make,desc", [(drone_a, "drone_a.yaml"), (drone_b, "drone_b.yaml")])
def test_end_to_end_onboarding_matches_truth(make, desc):
    af, sim, _m, res, ob = _onboard(make, desc)
    vm = res.vm
    assert res.ok and not ob.pilot.ra.history, res.warnings
    assert vm.u_hover == pytest.approx(af.u_hover, rel=0.05)
    assert vm.thrust_to_weight == pytest.approx(af.thrust_to_weight, rel=0.05)
    assert abs(vm.latency - af.latency) < 0.015
    assert vm.tau_rate == pytest.approx(1.96 * af.motor_tau, rel=0.30)   # firmware rate-loop constant
    assert vm.drag_k == pytest.approx(af.drag_quad / af.mass, rel=0.30)
    assert sim.on_ground and not sim.p[2] > 0.01                          # landed
    assert res.high_speed_allowed == (af.thrust_to_weight >= 2.0)


def test_fingerprint_catches_hidden_payload():
    af, _sim, m, res, _ob = _onboard(drone_b, "drone_b.yaml")
    same, _ = make_fi(af, seed=3)
    ok = fingerprint(same, m, res.vm)
    assert ok.passed and ok.mismatch < 0.03
    heavy, sim_h = make_fi(af, seed=4, extra_mass=0.6)                     # unannounced payload
    fp = fingerprint(heavy, m, res.vm)
    true_uh = sim_h.m * 9.81 / (af.n_motors * af.f_max)
    assert not fp.passed and fp.mismatch > 0.08
    assert fp.vm.u_hover == pytest.approx(true_uh, rel=0.05)              # re-identified
