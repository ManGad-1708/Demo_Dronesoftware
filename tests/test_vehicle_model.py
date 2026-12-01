import math

import pytest

from sar_autonomy.vehicle_model import G, VehicleModel


def test_defaults_are_conservative():
    vm = VehicleModel()
    assert (vm.u_hover, vm.tau_rate, vm.latency, vm.drag_k) == (0.5, 0.1, 0.1, 0.05)
    assert math.degrees(vm.max_tilt_rad) == pytest.approx(20.0)
    assert vm.confidence == "default"


def test_derived_fields():
    vm = VehicleModel(u_hover=0.25, tilt_limit_deg=45.0)
    assert vm.thrust_to_weight == pytest.approx(4.0)
    assert vm.a_max_up == pytest.approx(G * (0.9 / 0.25 - 1))
    assert vm.max_tilt_rad == pytest.approx(math.radians(45.0))          # descriptor limit binds
    assert vm.a_max_lat == pytest.approx(0.7 * G * 1.0)
    heavy = VehicleModel(u_hover=0.7, tilt_limit_deg=45.0)
    assert heavy.max_tilt_rad == pytest.approx(math.acos(0.7 / 0.85))    # thrust margin binds


def test_yaml_round_trip(tmp_path):
    vm = VehicleModel(u_hover=0.3125, tau_rate=0.042, latency=0.031, drag_k=0.0123,
                      tilt_limit_deg=45, d_sense=5.0, perception_latency=0.05, envelope_v_max=4.4,
                      airframe_name="x")
    vm.stamp()
    path = tmp_path / "vm.yaml"
    vm.save(path)
    back = VehicleModel.load(path)
    assert back == vm
    inf = VehicleModel()
    inf.save(path)
    assert math.isinf(VehicleModel.load(path).envelope_v_max)
