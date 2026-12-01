import math

import numpy as np
import pytest
from conftest import ROOT, make_fi

from sar_autonomy.discovery import discover, load_descriptor
from sar_autonomy.missions import (
    Corridors,
    MissionRunner,
    common_rectangle,
    corridor_sweep,
    lawnmower,
    track_spacing,
    yaw_mode_for,
)
from sar_autonomy.sim import drone_a, drone_b
from sar_autonomy.vehicle_model import VehicleModel


def _manifest(make, desc):
    fi, _ = make_fi(make())
    return discover(fi, load_descriptor(ROOT / "airframes" / desc))


def test_generators():
    wps = common_rectangle(laps=2)
    assert len(wps) == 2 + 8 + 1 and wps[0][2] == 0 and wps[-1][2] == 0
    sweep, cor = corridor_sweep(length=25, n_corridors=4, spacing=5)
    assert all(cor.distance(w[:2]) < 1e-9 for w in sweep[1:-1])
    assert cor.distance(np.array([10.0, 2.5])) == pytest.approx(2.5)
    mb = _manifest(drone_b, "drone_b.yaml")
    s = track_spacing(mb, 30.0)
    assert s == pytest.approx(0.8 * 2 * 30 * math.tan(math.radians(25.0)))
    lm = lawnmower(mb, size=(120, 60), alt=30)
    ys = sorted({round(w[1], 6) for w in lm if w[2] == 30})
    assert np.max(np.diff(ys)) <= s + 1e-9 and ys[-1] == pytest.approx(60.0)


def test_yaw_mode_follows_sensor_fov():
    assert yaw_mode_for(_manifest(drone_a, "drone_a.yaml")) == "velocity"   # forward depth camera
    assert yaw_mode_for(_manifest(drone_b, "drone_b.yaml")) == "fixed"      # 360 deg LiDAR


def _identified(af, tilt):
    # stands in for an onboarding result (onboarding itself is tested end to end elsewhere)
    return VehicleModel(u_hover=af.u_hover, tau_rate=1.96 * af.motor_tau, latency=af.latency,
                        drag_k=af.drag_quad / af.mass, tilt_limit_deg=tilt, d_sense=0.0,
                        perception_latency=0.05, confidence="identified")


@pytest.mark.parametrize("make,desc,tilt,hs", [(drone_a, "drone_a.yaml", 45, True), (drone_b, "drone_b.yaml", 30, False)])
def test_common_course_runs_on_both(make, desc, tilt, hs):
    af = make()
    m = _manifest(make, desc)
    vm = _identified(af, tilt).copy(d_sense=m.d_sense_m, perception_latency=m.perception_latency_s)
    fi, sim = make_fi(af, seed=5)
    res = MissionRunner(fi, vm, m, hs).run("common", common_rectangle(laps=1))
    assert res.completed and not res.trips
    assert res.peak_speed <= res.v_max + 0.05 and res.peak_speed > 0.8 * res.v_max
    assert res.max_track_err < 0.8 and sim.on_ground


def test_corridor_metric():
    c = Corridors([(np.array([0.0, 0.0]), np.array([10.0, 0.0]))])
    assert c.distance(np.array([5.0, 0.7])) == pytest.approx(0.7)
    assert c.distance(np.array([12.0, 0.0])) == pytest.approx(2.0)
