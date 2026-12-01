from pathlib import Path

import pytest

from sar_autonomy.flight_interface import SimFlightInterface
from sar_autonomy.sim import MultirotorSim, SimFirmware

ROOT = Path(__file__).resolve().parents[1]


def make_fi(af, p0=(0.0, 0.0, 0.0), airborne=False, seed=1, **sim_kw):
    sim = MultirotorSim(af, p0=p0, airborne=airborne, seed=seed, **sim_kw)
    fi = SimFlightInterface(sim, SimFirmware(af, sim), seed=seed)
    return fi, sim


@pytest.fixture
def root() -> Path:
    return ROOT
