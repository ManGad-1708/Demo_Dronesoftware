"""CTBR position/attitude controller with L1 adaptive augmentation (BUILD_PLAN 3.4, 3.5).

The output is collective thrust (normalised so that the measured u_hover means
hover) plus body rates. The firmware's mixer maps that onto any motor geometry,
so nothing here depends on the motor count or layout. Every gain comes from the
Vehicle Model.

Frames: world ENU (z up), body FLU. SI units.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field

import numpy as np

from .flight_interface import VehicleState
from .governor import attitude_gain
from .vehicle_model import G, VehicleModel

E_Z = np.array([0.0, 0.0, 1.0])
RATE_LIMIT = 4.0          # rad/s
U_MIN, U_MAX = 0.05, 1.0


# --------------------------------------------------------------------------- geometry
def vee(m: np.ndarray) -> np.ndarray:
    return np.array([m[2, 1], m[0, 2], m[1, 0]])


def rot_from_b3_yaw(b3: np.ndarray, yaw: float) -> np.ndarray:
    """Rotation whose z axis is b3 and whose heading is as close to ``yaw`` as possible."""
    b1c = np.array([np.cos(yaw), np.sin(yaw), 0.0])
    b2 = np.cross(b3, b1c)
    n = np.linalg.norm(b2)
    if n < 1e-6:                       # b3 parallel to the desired heading (never in practice)
        b2 = np.cross(b3, np.array([-np.sin(yaw), np.cos(yaw), 0.0]))
        n = np.linalg.norm(b2)
    b2 /= n
    b1 = np.cross(b2, b3)
    return np.column_stack([b1, b2, b3])


def rot_from_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return rz @ ry @ rx


def yaw_of(R: np.ndarray) -> float:
    return float(np.arctan2(R[1, 0], R[0, 0]))


def tilt_of(R: np.ndarray) -> float:
    return float(np.arccos(np.clip(R[2, 2], -1.0, 1.0)))


# --------------------------------------------------------------------------- L1
class L1Adaptive:
    """Velocity-level L1 adaptive estimate of the lumped disturbance acceleration."""

    def __init__(self, vm: VehicleModel, a_s: float = 5.0, gamma: float = 25.0, omega_c: float = 3.0,
                 d_max: float = 0.6 * G, dt: float = 0.01):
        self.vm, self.a_s, self.gamma, self.omega_c, self.d_max, self.dt = vm, a_s, gamma, omega_c, d_max, dt
        self.v_hat: np.ndarray | None = None
        self.d_hat = np.zeros(3)
        self.d_f = np.zeros(3)
        self.active_time = 0.0
        self._u_hist: deque[float] = deque()

    def reset(self) -> None:
        self.active_time = 0.0
        self.v_hat = None
        self.d_hat[:] = 0.0
        self.d_f[:] = 0.0
        self._u_hist.clear()

    def remap(self, vm: VehicleModel) -> None:
        """Bumpless model switch: when u_hover changes, shift the disturbance estimate so
        the predicted acceleration (model + estimate) stays the same at the current thrust."""
        old = self.vm
        self.vm = vm
        # Only an estimate that has been adapting in flight encodes the old model's error.
        if self.v_hat is None or old.u_hover == vm.u_hover or self.active_time < 1.0:
            return
        u = self._u_hist[0] if self._u_hist else old.u_hover
        shift = u * G * (1.0 / vm.u_hover - 1.0 / old.u_hover) * E_Z
        self.d_hat = self.d_hat - shift
        self.d_f = self.d_f - shift

    def _applied_u(self, u_cmd: float) -> float:
        """Commands reach the motors after the measured latency: use the delayed one."""
        self._u_hist.append(u_cmd)
        n = max(1, round(self.vm.latency / self.dt) + 1)
        while len(self._u_hist) > n:
            self._u_hist.popleft()
        return self._u_hist[0]

    def update(self, v: np.ndarray, R: np.ndarray, u_cmd: float, frozen: bool) -> np.ndarray:
        dt, vm = self.dt, self.vm
        if not (np.isfinite(u_cmd) and np.all(np.isfinite(v)) and np.all(np.isfinite(R))):
            return self.d_f              # never let a bad sample poison the estimator
        u = self._applied_u(u_cmd)
        if self.v_hat is None or frozen:
            self.v_hat = v.copy()
            return self.d_f
        self.active_time += dt
        a_model = (u / vm.u_hover) * G * R[:, 2] - G * E_Z - vm.drag_k * np.linalg.norm(v) * v
        err = self.v_hat - v
        self.v_hat = self.v_hat + dt * (a_model + self.d_hat - self.a_s * err)
        self.d_hat = self.d_hat - dt * self.gamma * err
        n = np.linalg.norm(self.d_hat)
        if n > self.d_max:
            self.d_hat *= self.d_max / n
        self.d_f = self.d_f + dt * self.omega_c * (self.d_hat - self.d_f)
        if not np.all(np.isfinite(self.d_f)):
            self.reset()
        return self.d_f


# --------------------------------------------------------------------------- controller
@dataclass
class Reference:
    p: np.ndarray
    v: np.ndarray = field(default_factory=lambda: np.zeros(3))
    a: np.ndarray = field(default_factory=lambda: np.zeros(3))
    yaw: float = 0.0
    v_limit: float | None = None      # governor speed limit (horizontal ground speed), m/s


V_LIMIT_GAIN = 3.0   # 1/s: deceleration per m/s of horizontal over-speed


@dataclass
class Command:
    u: float
    rates: np.ndarray
    a_des: np.ndarray
    b3_des: np.ndarray

    def finite(self) -> bool:
        return bool(np.isfinite(self.u) and np.all(np.isfinite(self.rates)))


class PositionController:
    def __init__(self, vm: VehicleModel, use_l1: bool = True, dt: float = 0.01):
        self.use_l1 = use_l1
        self.dt = dt
        self.set_model(vm)
        self.last_u = vm.u_hover

    def set_model(self, vm: VehicleModel) -> None:
        self.vm = vm
        self.k_att = attitude_gain(vm)
        self.w_n = self.k_att / 4.0
        # time for a commanded acceleration to appear: link latency, rate loop, attitude loop
        self.lead = vm.latency + vm.tau_rate + 1.0 / self.k_att
        self.zeta = 0.85
        self.kp = self.w_n ** 2
        self.kd = 2.0 * self.zeta * self.w_n
        # Vertical acceleration acts through collective thrust directly (no attitude
        # loop in between), so it runs one cascade level faster (BUILD_PLAN 3.4).
        self.w_nz = min(self.k_att / 1.5, 4.0)
        self.kpz = self.w_nz ** 2
        self.kdz = 2.0 * self.zeta * self.w_nz
        self.KP = np.array([self.kp, self.kp, self.kpz])
        self.KD = np.array([self.kd, self.kd, self.kdz])
        if not hasattr(self, "l1"):
            self.l1 = L1Adaptive(vm, dt=self.dt)
        else:
            self.l1.remap(vm)

    # -- helpers -----------------------------------------------------------
    def disturbance(self, state: VehicleState, frozen: bool) -> np.ndarray:
        d = self.l1.update(state.v, state.R, self.last_u, frozen)
        return d if self.use_l1 else np.zeros(3)

    def _attitude(self, state: VehicleState, R_d: np.ndarray, gain_scale: float) -> np.ndarray:
        R = state.R
        e_R = 0.5 * vee(R_d.T @ R - R.T @ R_d)
        return np.clip(-self.k_att * gain_scale * e_R, -RATE_LIMIT, RATE_LIMIT)

    def _thrust(self, T: np.ndarray, R: np.ndarray) -> float:
        return float(np.clip(T @ R[:, 2] / G * self.vm.u_hover, U_MIN, U_MAX))

    def tilt_limit(self, T: np.ndarray) -> np.ndarray:
        tmax = np.tan(self.vm.max_tilt_rad)
        th = T[:2]
        n = np.linalg.norm(th)
        lim = max(T[2], 0.1 * G) * tmax
        if n > lim:
            T = np.r_[th * lim / n, T[2]]
        return T

    # -- main position mode ------------------------------------------------
    def compute(self, state: VehicleState, ref: Reference, gain_scale: float = 1.0,
                frozen: bool = False) -> Command:
        vm = self.vm
        d_f = self.disturbance(state, frozen)
        kp, kd = self.KP * gain_scale ** 2, self.KD * gain_scale
        v = state.v
        a_des = (ref.a + kp * (ref.p - state.p) + kd * (ref.v - v)
                 + vm.drag_k * np.linalg.norm(v) * v - d_f)
        if ref.v_limit is not None:
            # governor clamp on the achieved speed, not only the planned one: gusts and
            # wind shifts at turns can push ground speed past the limit. It looks ahead by
            # the actuation lag so braking starts before the limit is crossed.
            sp = float(np.linalg.norm(v[:2]))
            acc = state.acc_w if np.all(np.isfinite(state.acc_w)) else np.zeros(3)
            sp_pred = float(np.linalg.norm(v[:2] + acc[:2] * self.lead))
            excess = max(sp, sp_pred) - ref.v_limit
            if excess > 0.0 and sp > 1e-6:
                vh = v[:2] / sp
                along = float(np.dot(a_des[:2], vh))
                if along > 0.0:                       # stop pushing forward
                    a_des[:2] -= along * vh
                a_des[:2] -= V_LIMIT_GAIN * excess * vh
        ah = a_des[:2]
        n = np.linalg.norm(ah)
        if n > vm.a_max_lat:
            a_des[:2] = ah * vm.a_max_lat / n
        a_des[2] = np.clip(a_des[2], -0.6 * G, vm.a_max_up)
        T = self.tilt_limit(a_des + G * E_Z)
        b3 = T / np.linalg.norm(T)
        R_d = rot_from_b3_yaw(b3, ref.yaw)
        rates = self._attitude(state, R_d, gain_scale)
        u = self._thrust(T, state.R)
        if np.isfinite(u):
            self.last_u = u
        return Command(u, rates, a_des, b3)

    # -- attitude mode (used by onboarding) ----------------------------------
    def attitude_mode(self, state: VehicleState, roll: float, pitch: float, yaw: float,
                      z_ref: float, vz_ref: float = 0.0, hold_altitude: bool = True,
                      frozen: bool = False) -> Command:
        """Fly a desired tilt (roll/pitch, rad, FLU: +pitch tips the nose down -> +x accel)
        while holding altitude with the vertical channel of the position loop."""
        d_f = self.disturbance(state, frozen)
        az = 0.0
        if hold_altitude:
            az = self.kpz * (z_ref - state.p[2]) + self.kdz * (vz_ref - state.v[2]) - d_f[2]
            az = float(np.clip(az, -0.6 * G, self.vm.a_max_up))
        R_d = rot_from_rpy(roll, pitch, yaw)
        rates = self._attitude(state, R_d, 1.0)
        b3 = state.R[:, 2]
        u = float(np.clip((az + G) / max(b3[2], 0.3) / G * self.vm.u_hover, U_MIN, U_MAX))
        self.last_u = u
        return Command(u, rates, np.array([0.0, 0.0, az]), R_d[:, 2])
