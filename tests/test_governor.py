import math

import pytest

from sar_autonomy.governor import attitude_gain, speed_limit, stopping_speed
from sar_autonomy.vehicle_model import VehicleModel


@pytest.mark.parametrize("d,a,t,expected", [(15, 8, 0.08, 14.9), (8, 3, 0.20, 6.4), (4, 5, 0.15, 5.6)])
def test_reference_values(d, a, t, expected):
    v = stopping_speed(d, a, t)
    assert abs(v - expected) < 0.1
    assert v * t + v * v / (2 * a) == pytest.approx(d)   # stops exactly at the edge


def test_attitude_gain_clipped():
    assert attitude_gain(VehicleModel(tau_rate=0.01, latency=0.005)) == 12.0
    assert attitude_gain(VehicleModel(tau_rate=0.3, latency=0.2)) == 2.0


def test_mode_cap_and_binding():
    vm = VehicleModel(u_hover=0.25, tau_rate=0.04, latency=0.03, drag_k=0.012,
                      tilt_limit_deg=45, d_sense=20.0, perception_latency=0.1)
    fast = speed_limit(vm, high_speed_allowed=True)
    slow = speed_limit(vm, high_speed_allowed=False)
    assert fast.v_max > 5.0 and fast.binding == "stopping distance"
    assert slow.v_max == 5.0 and slow.binding == "mode cap"
    assert speed_limit(vm.copy(envelope_v_max=3.0), True).v_max == 3.0


def test_better_hardware_is_faster():
    base = VehicleModel(u_hover=0.7, tau_rate=0.05, latency=0.05, drag_k=0.01,
                        tilt_limit_deg=40, d_sense=6.0, perception_latency=0.05)
    v0 = speed_limit(base, True).v_max
    assert speed_limit(base.copy(d_sense=12.0), True).v_max > v0      # longer sensing
    assert speed_limit(base.copy(u_hover=0.3), True).v_max > v0       # more thrust
    assert speed_limit(base.copy(latency=0.02), True).v_max > v0      # lower latency
    assert speed_limit(base, True, d_sense=0.5).v_max == 0.0          # blind: stop
    assert math.isfinite(speed_limit(base, False, d_sense=0.0, obstacle_free=True).v_max)
