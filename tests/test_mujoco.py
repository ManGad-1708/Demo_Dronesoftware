import math

import numpy as np
import pytest
from conftest import ROOT

pytest.importorskip("mujoco")

from sar_autonomy.discovery import discover, load_descriptor  # noqa: E402
from sar_autonomy.flight_interface import SimFlightInterface  # noqa: E402
from sar_autonomy.onboarding import Onboarding  # noqa: E402
from sar_autonomy.sensors import Extrinsics, camera_rays, pixel_ray, to_world_points  # noqa: E402
from sar_autonomy.sim import SimFirmware, drone_a, drone_b  # noqa: E402
from sar_autonomy.sim.mujoco_sensors import (  # noqa: E402
    DepthCameraSim,
    LidarSim,
    Mount,
    ThermalCameraSim,
)
from sar_autonomy.sim.mujoco_sim import Box, MujocoMultirotorSim, Person, WorldSpec  # noqa: E402


def _fi(af, **kw):
    sim = MujocoMultirotorSim(af, **kw)
    return SimFlightInterface(sim, SimFirmware(af, sim), seed=1), sim


@pytest.mark.parametrize("make", [drone_a, drone_b])
def test_open_loop_hover_and_rate_step(make):
    af = make()
    fi, sim = _fi(af, p0=(0, 0, 2), airborne=True)
    fi.arm()
    for _ in range(200):
        fi.send_ctbr(af.u_hover, np.zeros(3))
        fi.wait_next_cycle()
    assert abs(sim.p[2] - 2.0) < 0.02
    for _ in range(30):
        fi.send_ctbr(af.u_hover, np.array([1.0, 0, 0]))
        fi.wait_next_cycle()
    assert sim.w[0] == pytest.approx(1.0, abs=0.05)


def test_starts_on_ground_and_records_collisions():
    af = drone_a()
    world = WorldSpec(boxes=[Box((1.5, 0, 1.0), (0.1, 2.0, 1.0), name="wall")])
    fi, sim = _fi(af, world=world)
    assert sim.on_ground and abs(sim.p[2]) < 1e-6 and not sim.collisions
    sim2 = MujocoMultirotorSim(af, world=world, p0=(0, 0, 1.0), airborne=True)
    sim2.data.qvel[0] = 3.0                         # coast into the wall
    for _ in range(500):
        sim2.step(np.full(4, af.u_hover * af.f_max))
    assert sim2.collisions and sim2.collisions[0][1] == "wall"


def test_onboarding_on_mujoco_matches_truth():
    af = drone_a()
    fi, sim = _fi(af)
    d = load_descriptor(ROOT / "airframes" / "drone_a.yaml")
    res = Onboarding(fi, discover(fi, d), d).run()
    assert res.ok and res.vm.u_hover == pytest.approx(af.u_hover, rel=0.05)
    assert abs(res.vm.latency - af.latency) < 0.015 and not sim.collisions


def test_depth_and_lidar_see_a_wall_at_the_right_place():
    af = drone_b()
    world = WorldSpec(boxes=[Box((6.0, 0, 2.0), (0.1, 5.0, 2.0), name="wall")])
    sim = MujocoMultirotorSim(af, world=world, p0=(0, 0, 1.5), airborne=True)
    ext = [0.08, 0.0, 0.02, 0, 0, 0]
    depth = DepthCameraSim(sim, Mount.from_list(ext), latency=0.0, sigma_k=0.0)
    frame = depth._capture()
    pts = to_world_points(frame, Extrinsics.from_list(ext), sim.p + np.array([0, 0, sim._gear_offset]), sim.R)
    near_wall = pts[np.abs(pts[:, 0] - 5.9) < 0.05]
    assert len(near_wall) > 0.3 * len(pts)          # the wall fills the view, 5.9 m ahead
    lidar = LidarSim(sim, Mount.from_list([0, 0, 0.12, 0, 0, 0]), latency=0.0, sigma=0.0)
    r = lidar._capture().ranges
    assert np.nanmin(r) == pytest.approx(5.9, abs=0.05)


def test_thermal_sees_a_person_warm():
    af = drone_b()
    world = WorldSpec(people=[Person((0.0, 0.0), temp_c=33.0)], ground_temp_c=18.0)
    sim = MujocoMultirotorSim(af, world=world, p0=(0, 0, 15.0), airborne=True)
    cam = ThermalCameraSim(sim, Mount.from_list([0.1, 0, -0.08, 0, math.pi / 2, 0]), latency=0.0, noise=0.0)
    img = cam._capture().temps
    assert img.max() > 30.0 and np.median(img) < 21.0


def test_camera_ray_helpers_agree():
    rays = camera_rays(8, 6, 60.0, 45.0)
    assert np.allclose(np.linalg.norm(rays, axis=1), 1.0)
    assert np.allclose(rays[0], pixel_ray(0.5, 0.5, 8, 6, 60.0, 45.0))
    assert rays[0][1] > 0 and rays[0][2] > 0       # top-left pixel looks left and up
