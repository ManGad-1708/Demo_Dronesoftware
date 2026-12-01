import ast
from pathlib import Path

import numpy as np
import pytest

from sar_autonomy.discovery import discover, gate_missions, load_descriptor
from sar_autonomy.flight_interface import SimFlightInterface
from sar_autonomy.sim import (
    MultirotorSim,
    SimFirmware,
    allocation_matrix,
    drone_a,
    drone_b,
    ring_geometry,
)

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("n,start", [(4, 45.0), (6, 30.0), (8, 22.5)])
def test_mixer_reproduces_wrench(n, start):
    xy, spin = ring_geometry(n, 0.2, start)
    A = allocation_matrix(xy, spin, 0.015)
    wrench = np.array([20.0, 0.3, -0.2, 0.05])
    f = np.linalg.pinv(A) @ wrench
    assert np.allclose(A @ f, wrench, atol=1e-9)


@pytest.mark.parametrize("make", [drone_a, drone_b])
def test_open_loop_hover_holds(make):
    af = make()
    sim = MultirotorSim(af, p0=(0, 0, 2), airborne=True)
    fi = SimFlightInterface(sim, SimFirmware(af, sim))
    fi.arm()
    for _ in range(200):
        fi.send_ctbr(af.u_hover, np.zeros(3))
        fi.wait_next_cycle()
    assert abs(sim.p[2] - 2.0) < 0.01


def _manifest(make, desc):
    af = make()
    sim = MultirotorSim(af)
    fi = SimFlightInterface(sim, SimFirmware(af, sim))
    return discover(fi, load_descriptor(ROOT / "airframes" / desc))


def test_discovery_drone_a():
    m = _manifest(drone_a, "drone_a.yaml")
    assert m.motor_count == 4 and m.estimator == "visual_inertial_odometry"
    assert m.missions["indoor_search"]["allowed"] and not m.missions["outdoor_search"]["allowed"]
    assert not m.warnings


def test_discovery_drone_b_and_tw_gating():
    m = _manifest(drone_b, "drone_b.yaml")
    assert m.motor_count == 6 and m.estimator == "lidar_inertial_odometry"
    assert all(v["allowed"] for v in m.missions.values())
    gated = gate_missions(m, thrust_to_weight=1.89)
    assert not gated["high_speed"]["allowed"] and gated["outdoor_search"]["allowed"]
    assert not any(v["allowed"] for v in gate_missions(m, thrust_to_weight=1.3).values())


def test_no_sim_leak():
    """Autonomy modules must not import the simulator's ground truth."""
    allowed = {"flight_interface.py", "flight_interface_mujoco.py"}
    pkg = ROOT / "sar_autonomy"
    for path in pkg.rglob("*.py"):
        if path.name in allowed or path.relative_to(pkg).parts[0] == "sim":
            continue
        tree = ast.parse(path.read_text(encoding="utf-8"))
        for node in ast.walk(tree):
            if isinstance(node, ast.ImportFrom) and node.module and "sim" in node.module.split("."):
                raise AssertionError(f"{path.name} imports {node.module}")
            if isinstance(node, ast.Import) and any("sar_autonomy.sim" in a.name for a in node.names):
                raise AssertionError(f"{path.name} imports the simulator")
