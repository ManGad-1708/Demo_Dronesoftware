"""Odometry + GNSS fusion with indoor/outdoor handover (BUILD_PLAN 3.2, 3.3).

The local odometry (VIO or LIO, chosen from the manifest) is smooth but drifts;
GNSS is absolute but noisy and disappears indoors. The estimate is

    p_map = p_odom + offset

* GNSS quality good (enough satellites, low HDOP): ``offset`` is pulled towards
  ``gnss - p_odom`` through a slow filter, anchoring the map frame to GNSS
* GNSS lost (doorway): ``offset`` is frozen, so the estimate simply carries on
  in the same frame: no mode switch, no jump
* GNSS back after drift: the correction is rate-limited so the estimate slides
  back instead of jumping

On hardware OpenVINS / FAST-LIO2 supply ``p_odom`` and the result is fed to PX4
as VehicleVisualOdometry; here the simulator's drifting odometry stands in.
World ENU, metres.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

MIN_SATS = 8
MAX_HDOP = 2.0


@dataclass
class FusedState:
    t: float
    p: np.ndarray
    gnss_used: bool
    offset: np.ndarray


class HandoverEstimator:
    def __init__(self, tau: float = 3.0, max_slew: float = 0.3):
        """``tau``: time constant pulling the offset to GNSS, s.
        ``max_slew``: largest correction rate, m/s (bounds the slide after re-acquisition)."""
        self.tau, self.max_slew = tau, max_slew
        self.offset: np.ndarray | None = None
        self.anchored = False
        self.gnss_ok = False
        self._last_odom: tuple[float, np.ndarray] | None = None
        self._t_prev: float | None = None

    @staticmethod
    def quality_ok(fix) -> bool:
        return bool(fix.valid and fix.sats >= MIN_SATS and fix.hdop <= MAX_HDOP and np.all(np.isfinite(fix.p)))

    def update_odom(self, sample) -> FusedState:
        self._last_odom = (sample.t, sample.p.copy())
        if self.offset is None:
            self.offset = np.zeros(3)
        return FusedState(sample.t, sample.p + self.offset, self.gnss_ok, self.offset.copy())

    def update_gnss(self, fix) -> None:
        # time since the previous fix of any quality, capped: a long outage must not
        # license one big correction step on re-acquisition
        dt = min(1.0, max(1e-3, fix.t - self._t_prev)) if self._t_prev is not None else 0.0
        self._t_prev = fix.t
        self.gnss_ok = self.quality_ok(fix)
        if not self.gnss_ok or self._last_odom is None:
            return
        _, p_odom = self._last_odom
        target = fix.p - p_odom
        if not self.anchored:
            self.offset = target.copy()            # first good fix anchors the map frame
            self.anchored = True
            return
        step = (target - self.offset) * min(1.0, dt / self.tau)
        n = np.linalg.norm(step)
        if n > self.max_slew * dt:
            step *= self.max_slew * dt / n
        self.offset = self.offset + step
