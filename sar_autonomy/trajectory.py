"""Waypoints -> time-parameterised trajectories (BUILD_PLAN task 1.6).

Straight segments with trapezoidal velocity profiles that stop at every corner.
Speed and acceleration limits are passed in (from the governor and the Vehicle
Model), never hard-coded. ``sample(t)`` returns position, velocity, acceleration
and yaw in the world ENU frame. SI units.
"""
from __future__ import annotations

import itertools
import math
from dataclasses import dataclass

import numpy as np


@dataclass
class Limits:
    v_h: float            # horizontal speed limit, m/s
    a_h: float            # horizontal acceleration used for planning, m/s^2
    v_v: float = 1.5      # vertical speed limit, m/s
    a_v: float = 1.5      # vertical acceleration used for planning, m/s^2


class Segment:
    """Rest-to-rest straight line with a trapezoidal (or triangular) speed profile."""

    def __init__(self, p0, p1, lim: Limits, yaw: float, t0: float):
        self.p0, self.p1 = np.asarray(p0, float), np.asarray(p1, float)
        d = self.p1 - self.p0
        self.length = float(np.linalg.norm(d))
        self.dir = d / self.length if self.length > 1e-9 else np.zeros(3)
        h, z = float(np.linalg.norm(self.dir[:2])), abs(float(self.dir[2]))
        # the tightest per-axis limit along this direction
        self.v = min(lim.v_h / h if h > 1e-9 else math.inf, lim.v_v / z if z > 1e-9 else math.inf)
        self.a = min(lim.a_h / h if h > 1e-9 else math.inf, lim.a_v / z if z > 1e-9 else math.inf)
        if self.length < 1e-9:
            self.v = self.a = 1.0
        d_acc = self.v ** 2 / (2 * self.a)
        if 2 * d_acc > self.length:              # triangular: never reaches cruise
            self.v_peak = math.sqrt(self.length * self.a)
            self.t_acc, self.t_cruise = self.v_peak / self.a, 0.0
        else:
            self.v_peak = self.v
            self.t_acc = self.v / self.a
            self.t_cruise = (self.length - 2 * d_acc) / self.v
        self.duration = 2 * self.t_acc + self.t_cruise
        self.t0 = t0
        self.yaw = yaw

    def sample(self, t: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        tau = min(max(t - self.t0, 0.0), self.duration)
        a, vp, ta, tc = self.a, self.v_peak, self.t_acc, self.t_cruise
        if tau < ta:
            s, sd, sdd = 0.5 * a * tau ** 2, a * tau, a
        elif tau < ta + tc:
            s, sd, sdd = 0.5 * a * ta ** 2 + vp * (tau - ta), vp, 0.0
        elif tau < self.duration:
            r = self.duration - tau
            s, sd, sdd = self.length - 0.5 * a * r ** 2, a * r, -a
        else:
            s, sd, sdd = self.length, 0.0, 0.0
        return self.p0 + s * self.dir, sd * self.dir, sdd * self.dir


@dataclass
class TrajSample:
    p: np.ndarray
    v: np.ndarray
    a: np.ndarray
    yaw: float


class Trajectory:
    """Piecewise rest-to-rest trajectory through waypoints.

    yaw_mode "fixed" keeps ``yaw0``; "velocity" points the nose along each horizontal
    segment (perception-aware: the forward sensor looks where the drone goes) and
    adds a turn-in-place dwell at corners at ``yaw_rate``.
    """

    def __init__(self, waypoints, lim: Limits, yaw_mode: str = "fixed", yaw0: float = 0.0,
                 yaw_rate: float = 1.0, dwell: float = 0.0):
        pts = [np.asarray(w, float) for w in waypoints]
        self.segments: list[Segment] = []
        self.dwells: list[tuple[float, float, np.ndarray, float, float]] = []   # (t0, t1, p, yaw_a, yaw_b)
        t, yaw = 0.0, yaw0
        for a, b in itertools.pairwise(pts):
            d = b - a
            new_yaw = yaw
            if yaw_mode == "velocity" and np.linalg.norm(d[:2]) > 0.2:
                new_yaw = math.atan2(d[1], d[0])
            turn = abs(_wrap(new_yaw - yaw))
            t_dwell = dwell + (turn / yaw_rate if yaw_mode == "velocity" else 0.0)
            if t_dwell > 0:
                self.dwells.append((t, t + t_dwell, a, yaw, new_yaw))
                t += t_dwell
            seg = Segment(a, b, lim, new_yaw, t)
            self.segments.append(seg)
            t += seg.duration
            yaw = new_yaw
        self.duration = t
        self.end = pts[-1]
        self.end_yaw = yaw
        self.lim = lim

    def sample(self, t: float) -> TrajSample:
        if t <= 0.0:
            first = self.dwells[0] if self.dwells and self.dwells[0][0] == 0.0 else None
            p0 = self.segments[0].p0 if self.segments else self.end
            yaw = first[3] if first else (self.segments[0].yaw if self.segments else self.end_yaw)
            return TrajSample(p0.copy(), np.zeros(3), np.zeros(3), yaw)
        for t0, t1, p, ya, yb in self.dwells:
            if t0 <= t < t1:
                f = (t - t0) / (t1 - t0)
                return TrajSample(p.copy(), np.zeros(3), np.zeros(3), ya + f * _wrap(yb - ya))
        for seg in self.segments:
            if seg.t0 <= t < seg.t0 + seg.duration:
                p, v, a = seg.sample(t)
                return TrajSample(p, v, a, seg.yaw)
        return TrajSample(self.end.copy(), np.zeros(3), np.zeros(3), self.end_yaw)

    def peak_speed(self) -> float:
        return max((s.v_peak for s in self.segments), default=0.0)


class BrakeProfile:
    """Constant deceleration from (p0, v0) to rest along v0."""

    def __init__(self, p0, v0, a: float, yaw: float):
        self.p0, v0 = np.asarray(p0, float), np.asarray(v0, float)
        self.speed = float(np.linalg.norm(v0))
        self.dir = v0 / self.speed if self.speed > 1e-9 else np.zeros(3)
        self.a = a
        self.duration = self.speed / a if a > 0 else 0.0
        self.yaw = yaw
        self.end = self.p0 + self.dir * self.speed * self.duration / 2

    def sample(self, t: float) -> TrajSample:
        tau = min(max(t, 0.0), self.duration)
        p = self.p0 + self.dir * (self.speed * tau - 0.5 * self.a * tau ** 2)
        v = self.dir * (self.speed - self.a * tau)
        acc = -self.dir * self.a if 0.0 <= t < self.duration else np.zeros(3)
        return TrajSample(p, v, acc, self.yaw)


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi
