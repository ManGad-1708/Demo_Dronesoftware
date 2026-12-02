"""One API between the autonomy stack and whatever flight controller is underneath.

Backends:
  * SimFlightInterface - the Python simulator in sar_autonomy.sim (this repo)
  * Px4DdsFlightInterface / ArduPilotMavlinkFlightInterface - next milestone
    (ROS 2 + uXRCE-DDS / MAVROS). They implement exactly the same methods.
"""
from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

import numpy as np


@dataclass
class VehicleState:
    t: float
    p: np.ndarray      # position, world, m
    v: np.ndarray      # velocity, world, m/s
    R: np.ndarray      # body -> world rotation
    w: np.ndarray      # body rates, rad/s (gyro)
    acc_w: np.ndarray  # world-frame kinematic acceleration estimate, m/s^2
    healthy: bool = True


class FlightInterface(ABC):
    companion_dt: float = 0.01   # autonomy loop period (100 Hz)
    realtime: bool = False       # True when the vehicle keeps flying while the autonomy computes

    @abstractmethod
    def autopilot_version(self) -> dict: ...

    @abstractmethod
    def params(self) -> dict: ...

    @abstractmethod
    def enumerate_devices(self) -> list[dict]: ...

    @abstractmethod
    def arm(self) -> None: ...

    @abstractmethod
    def disarm(self) -> None: ...

    @abstractmethod
    def send_ctbr(self, thrust_norm: float, rates: np.ndarray) -> None: ...

    @abstractmethod
    def get_state(self) -> VehicleState: ...

    @abstractmethod
    def wait_next_cycle(self) -> None:
        """Block until the next autonomy cycle (real time on hardware, sim steps in SITL)."""


class SimFlightInterface(FlightInterface):
    def __init__(self, sim, firmware, pos_noise=0.005, vel_noise=0.01, gyro_noise=0.003, seed=1):
        self.sim = sim
        self.fw = firmware
        self.rng = np.random.default_rng(seed)
        self.pos_noise, self.vel_noise, self.gyro_noise = pos_noise, vel_noise, gyro_noise
        self.steps_per_cycle = max(1, round(self.companion_dt / sim.dt))

    def autopilot_version(self) -> dict:
        return self.fw.autopilot_version()

    def params(self) -> dict:
        return self.fw.params()

    def enumerate_devices(self) -> list[dict]:
        return [{"bus": s.bus, "id": s.device_id} for s in self.sim.af.sensors]

    def arm(self) -> None:
        self.fw.arm()

    def disarm(self) -> None:
        self.fw.disarm()

    def send_ctbr(self, thrust_norm: float, rates: np.ndarray) -> None:
        self.fw.set_ctbr(thrust_norm, rates)

    def get_state(self) -> VehicleState:
        s, n = self.sim, self.rng.standard_normal
        return VehicleState(
            t=s.t,
            p=s.p + self.pos_noise * n(3),
            v=s.v + self.vel_noise * n(3),
            R=s.R.copy(),
            w=s.w + self.gyro_noise * n(3),
            acc_w=s.a_world + 0.05 * n(3),
        )

    def wait_next_cycle(self) -> None:
        for _ in range(self.steps_per_cycle):
            self.fw.step()
