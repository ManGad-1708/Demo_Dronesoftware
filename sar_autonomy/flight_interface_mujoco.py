"""MuJoCo flight-interface backend: flight control + the drone's sensors.

Extends ``SimFlightInterface`` (firmware stand-in, CTBR with latency, noisy
state) with what the companion computer sees on its buses in the MuJoCo
world: depth / LiDAR / thermal frames, RGB person detections (emulated
detector), GNSS fixes, odometry, battery telemetry and a datalink flag.

Like ``SimFlightInterface`` this is the only autonomy-side module allowed to
touch the simulator. Sensors are created from the airframe's devices (the same
ids discovery matches) and mounted where the Drone Descriptor says.
"""
from __future__ import annotations

import math

from .flight_interface import SimFlightInterface
from .sim import SimFirmware, TrueAirframe
from .sim.mujoco_sensors import (
    DepthCameraSim,
    GnssSim,
    LidarSim,
    Mount,
    OdometrySim,
    RgbDetectorEmulator,
    SensorRig,
    ThermalCameraSim,
)
from .sim.mujoco_sim import MujocoMultirotorSim, WorldSpec

DEPTH_IDS = {"8086:0b07": 87.0, "8086:0b3a": 87.0, "03e7:2485": 72.0, "2b03:f880": 110.0}
DEPTH_VFOV = {87.0: 58.0, 72.0: 50.0, 110.0: 70.0}


def _mount(descriptor: dict, sensor_type: str, default) -> Mount:
    for s in (descriptor or {}).get("sensors", []) or []:
        if s.get("type") == sensor_type and s.get("extrinsics") is not None:
            return Mount.from_list(s["extrinsics"])
    return Mount.from_list(default)


class MujocoFlightInterface(SimFlightInterface):
    def __init__(self, af: TrueAirframe, world: WorldSpec | None = None, descriptor: dict | None = None,
                 indoor_regions=None, visibility: float = math.inf, seed: int = 1, sensors: bool = True,
                 **sim_kw):
        sim = MujocoMultirotorSim(af, world=world, seed=seed, **sim_kw)
        super().__init__(sim, SimFirmware(af, sim), seed=seed)
        self.link_ok = True
        self.rig = SensorRig()
        if not sensors:
            return
        ids = {s.device_id for s in af.sensors}
        dep = next((i for i in ids if i in DEPTH_IDS), None)
        if dep:
            h = DEPTH_IDS[dep]
            self.rig.depth = DepthCameraSim(sim, _mount(descriptor, "depth_camera", [0.1, 0, 0, 0, 0, 0]),
                                            hfov=h, vfov=DEPTH_VFOV[h], visibility=visibility, seed=seed)
            self.rig.rgb = RgbDetectorEmulator(sim, _mount(descriptor, "depth_camera", [0.1, 0, 0, 0, 0, 0]),
                                               hfov=h, vfov=DEPTH_VFOV[h], seed=seed + 7)
        if ids & {"livox:mid360", "ouster:os0"}:
            self.rig.lidar = LidarSim(sim, _mount(descriptor, "lidar_3d", [0, 0, 0.1, 0, 0, 0]),
                                      visibility=visibility, seed=seed)
        if ids & {"09cb:4007", "1e4e:0100"}:
            self.rig.thermal = ThermalCameraSim(sim, _mount(descriptor, "thermal", [0.1, 0, -0.05, 0, math.pi / 2, 0]),
                                                seed=seed)
        if any(i.startswith("gnss:") for i in ids):
            self.rig.gnss = GnssSim(sim, indoor_regions, seed=seed)
        self.rig.odom = OdometrySim(sim, seed=seed)

    # --- extra bus traffic -------------------------------------------------
    def read_sensors(self) -> dict[str, list]:
        """Frames published since the last call (each after its own latency)."""
        return self.rig.poll()

    def battery(self) -> dict:
        return self.sim.battery()

    # fault injection (tests / scenarios): functions of sim time
    link_schedule = None      # t -> bool (datalink up?)
    health_schedule = None    # t -> bool (estimator healthy?)

    def datalink_ok(self) -> bool:
        if self.link_schedule is not None:
            return bool(self.link_schedule(self.sim.t))
        return self.link_ok

    def get_state(self):
        st = super().get_state()
        if self.health_schedule is not None and not self.health_schedule(self.sim.t):
            st.healthy = False
        return st

    def collisions(self) -> list[tuple[float, str]]:
        return list(self.sim.collisions)
