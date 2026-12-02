"""On a real-time vehicle (PX4, hardware) identification fits must not pause the control loop."""
import numpy as np

from sar_autonomy.discovery import discover
from sar_autonomy.flight_interface import SimFlightInterface
from sar_autonomy.onboarding import Onboarding, fit_doublet
from sar_autonomy.sim import MultirotorSim, SimFirmware, drone_a


class RealtimeSimFI(SimFlightInterface):
    realtime = True


def _doublet_data():
    t = np.arange(0.0, 0.85, 0.01)
    steps = [(0.0, 1.0), (0.25, -2.0), (0.5, 1.0)]
    y = np.zeros_like(t)
    for ts, a in steps:
        x = np.clip(t - ts - 0.03, 0, None)
        y += a * (1 - np.exp(-x / 0.05))
    return t, y, steps


def test_fit_runs_in_worker_while_pilot_holds():
    af = drone_a()
    sim = MultirotorSim(af, seed=3)
    fi = RealtimeSimFI(sim, SimFirmware(af, sim), seed=3)
    ob = Onboarding(fi, discover(fi))
    fi.arm()
    target = ob.pilot.state.p.copy()
    n0 = len(ob.pilot.log)
    t, y, steps = _doublet_data()
    remote = ob._compute_holding(target, fit_doublet, t, y, steps)
    inline = fit_doublet(t, y, steps)
    assert remote[0]["d"] == inline[0]["d"] and remote[1]["tau"] == inline[1]["tau"]
    assert len(ob.pilot.log) > n0          # the control loop kept cycling while the worker computed
