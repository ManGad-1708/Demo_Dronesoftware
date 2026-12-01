"""Stand-in for the flight-controller firmware (PX4 / ArduPilot).

It does what the real firmware does for us in the design:
  * mixes collective thrust + body torques onto any motor geometry,
  * runs the fast body-rate loop,
  * exposes parameters and an autopilot-version message,
  * accepts collective-thrust + body-rate (CTBR) setpoints that arrive after a
    transport latency.

The rate-loop gains come from the true inertia. That stands in for the
firmware's own autotune (PX4 autotune / ArduPilot AutoTune), which the design
reuses rather than rebuilds.
"""
from __future__ import annotations

from collections import deque

import numpy as np

from .airframe import TrueAirframe
from .dynamics import MultirotorSim


class SimFirmware:
    def __init__(self, af: TrueAirframe, sim: MultirotorSim):
        self.af = af
        self.sim = sim
        A = sim.A
        self.mixer = np.linalg.pinv(A)          # (n, 4)
        self.J = af.inertia
        # well-damped rate loop given motor lag: zeta ~0.7  ->  w_b = 1 / (1.96 tau_m)
        self.rate_bw = 1.0 / (1.96 * af.motor_tau)
        self.armed = False
        self._queue: deque[tuple[float, float, np.ndarray]] = deque()
        # a vehicle spawned airborne starts as if the firmware were holding hover
        u0 = 0.0 if sim.on_ground else sim.m * 9.81 / (af.n_motors * af.f_max)
        self._active = (u0, np.zeros(3))

    # --- what a real FC exposes over MAVLink --------------------------------
    def autopilot_version(self) -> dict:
        return {"autopilot": "PX4-SITL-standin", "version": "1.15-sim", "capabilities": ["OFFBOARD", "CTBR"]}

    def params(self) -> dict:
        af = self.af
        has_gnss = any(s.bus == "fc" and s.device_id.startswith("gnss") for s in af.sensors)
        return {
            "FRAME_CLASS": "multirotor",
            "FRAME_TYPE": af.frame,
            "MOT_COUNT": af.n_motors,
            "BAT_CELLS": af.battery_cells,
            "SENS_GNSS_EN": int(has_gnss),
            "SENS_IMU_COUNT": 2,
            "SENS_BARO_EN": 1,
            "CAL_ACC_OK": 1,
            "CAL_GYRO_OK": 1,
            "CAL_MAG_OK": 1,
        }

    # --- offboard interface --------------------------------------------------
    def arm(self) -> None:
        self.armed = True

    def disarm(self) -> None:
        self.armed = False

    def set_ctbr(self, thrust_norm: float, rates: np.ndarray) -> None:
        """Queue a setpoint; it becomes active after the link latency."""
        self._queue.append((self.sim.t + self.af.latency, float(thrust_norm), np.asarray(rates, float).copy()))

    def step(self) -> None:
        sim, af = self.sim, self.af
        while self._queue and self._queue[0][0] <= sim.t + 1e-12:
            _, u, r = self._queue.popleft()
            self._active = (u, r)
        if not self.armed:
            sim.step(np.zeros(af.n_motors))
            return
        u, rates_sp = self._active
        u = min(max(float(u), 0.0), 1.0)
        w = sim.w
        Jw = self.J * w
        gyro = np.array([w[1] * Jw[2] - w[2] * Jw[1], w[2] * Jw[0] - w[0] * Jw[2], w[0] * Jw[1] - w[1] * Jw[0]])
        tau = self.J * self.rate_bw * (rates_sp - w) + gyro
        f_c = np.full(af.n_motors, u * af.f_max)                 # collective share
        f_t = self.mixer @ np.r_[0.0, tau]                       # torque share
        # attitude priority: scale the torque share down if motors would saturate
        s = 1.0
        for fc, ft in zip(f_c, f_t):
            if ft > 1e-9:
                s = min(s, (af.f_max - fc) / ft)
            elif ft < -1e-9:
                s = min(s, fc / -ft)
        s = float(np.clip(s, 0.0, 1.0))
        sim.step(f_c + s * f_t)
