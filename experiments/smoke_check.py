"""Smoke check for what exists so far: both drones hold hover at their true u_hover,
the rate loop tracks a step, and discovery builds the right manifests."""
from pathlib import Path

import numpy as np

from sar_autonomy.discovery import discover, load_descriptor
from sar_autonomy.flight_interface import SimFlightInterface
from sar_autonomy.sim import MultirotorSim, SimFirmware, drone_a, drone_b

ROOT = Path(__file__).resolve().parents[1]

for af, desc in [(drone_a(), "drone_a.yaml"), (drone_b(), "drone_b.yaml")]:
    sim = MultirotorSim(af, p0=(0, 0, 2), airborne=True)
    fw = SimFirmware(af, sim)
    fi = SimFlightInterface(sim, fw)
    fi.arm()
    for _ in range(300):  # 3 s open-loop hover
        fi.send_ctbr(af.u_hover, np.zeros(3))
        fi.wait_next_cycle()
    z = sim.p[2]
    for _ in range(30):   # 0.3 s roll-rate step
        fi.send_ctbr(af.u_hover, np.array([1.0, 0, 0]))
        fi.wait_next_cycle()
    m = discover(fi, load_descriptor(ROOT / "airframes" / desc))
    print(f"{af.name}: TW={af.thrust_to_weight:.2f} hover z={z:.3f} m, roll rate after step={sim.w[0]:.2f} rad/s")
    print(f"  estimator={m.estimator}  d_sense={m.d_sense_m} m  "
          f"missions={ {k: v['allowed'] for k, v in m.missions.items()} }  warnings={m.warnings}")
