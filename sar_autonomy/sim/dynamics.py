"""6-DoF rigid-body multirotor dynamics with arbitrary rotor geometry.

World frame: x east, y north, z up. Body frame: x forward, y left, z up.
Each rotor produces thrust along body +z through a first-order motor lag.
"""
from __future__ import annotations

import numpy as np

from .airframe import G, TrueAirframe


def skew(w: np.ndarray) -> np.ndarray:
    return np.array([[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]])


def rodrigues(phi: np.ndarray) -> np.ndarray:
    """Rotation matrix for rotation vector phi."""
    th = np.linalg.norm(phi)
    if th < 1e-12:
        return np.eye(3) + skew(phi)
    k = skew(phi / th)
    return np.eye(3) + np.sin(th) * k + (1.0 - np.cos(th)) * k @ k


def allocation_matrix(rotor_xy: np.ndarray, spin: np.ndarray, k_m: float) -> np.ndarray:
    """Map per-motor thrusts (n,) to [collective thrust, tau_x, tau_y, tau_z]."""
    x, y = rotor_xy[:, 0], rotor_xy[:, 1]
    return np.vstack([np.ones_like(x), y, -x, -spin * k_m])


class MultirotorSim:
    def __init__(
        self,
        af: TrueAirframe,
        dt: float = 0.002,
        p0=(0.0, 0.0, 0.0),
        airborne: bool = False,
        wind=(0.0, 0.0, 0.0),
        gust_std: float = 0.0,
        extra_mass: float = 0.0,
        seed: int = 0,
    ):
        self.af = af
        self.dt = dt
        self.m = af.mass + extra_mass
        self.J = af.inertia.copy()
        self.A = allocation_matrix(af.rotor_xy, af.spin, af.k_m)
        self.wind_mean = np.asarray(wind, float)
        self.gust_std = gust_std
        self.rng = np.random.default_rng(seed)
        self.gust = np.zeros(3)

        self.t = 0.0
        self.p = np.asarray(p0, float).copy()
        self.v = np.zeros(3)
        self.R = np.eye(3)
        self.w = np.zeros(3)
        self.f = np.full(af.n_motors, self.m * G / af.n_motors if airborne else 0.0)
        self.on_ground = not airborne and self.p[2] <= 0.0
        self.a_world = np.zeros(3)

    # ------------------------------------------------------------------
    def wind(self) -> np.ndarray:
        return self.wind_mean + self.gust

    def step(self, f_cmd: np.ndarray) -> None:
        af, dt = self.af, self.dt
        f_cmd = np.clip(f_cmd, 0.0, af.f_max)
        alpha = 1.0 - np.exp(-dt / af.motor_tau)
        self.f += alpha * (f_cmd - self.f)

        # Ornstein-Uhlenbeck gusts (correlation time ~2 s)
        if self.gust_std > 0:
            theta = 0.5
            self.gust += -theta * self.gust * dt + self.gust_std * np.sqrt(2 * theta * dt) * self.rng.standard_normal(3)

        wrench = self.A @ self.f
        thrust, tau = wrench[0], wrench[1:]
        v_rel = self.v - self.wind()
        drag = -af.drag_quad * np.linalg.norm(v_rel) * v_rel
        a = self.R[:, 2] * thrust / self.m + drag / self.m - np.array([0.0, 0.0, G])

        # ground contact: sits still until thrust exceeds weight
        if self.on_ground:
            if thrust * self.R[2, 2] > self.m * G:
                self.on_ground = False
            else:
                self.v[:] = 0.0
                self.w[:] = 0.0
                self.a_world = np.zeros(3)
                self.t += dt
                return

        w_dot = (tau - np.cross(self.w, self.J * self.w)) / self.J
        self.v += a * dt
        self.p += self.v * dt
        self.w += w_dot * dt
        self.R = self.R @ rodrigues(self.w * dt)
        self.a_world = a

        if self.p[2] < 0.0:  # landed / hit the ground
            self.p[2] = 0.0
            self.v[:] = 0.0
            self.w[:] = 0.0
            self.on_ground = True

        # keep R orthonormal
        self._k = getattr(self, "_k", 0) + 1
        if self._k % 25 == 0:
            u, _, vt = np.linalg.svd(self.R)
            self.R = u @ vt
        self.t += dt

    def specific_force_body(self) -> np.ndarray:
        """What an accelerometer measures (body frame)."""
        return self.R.T @ (self.a_world + np.array([0.0, 0.0, G]))
