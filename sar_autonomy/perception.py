"""Live sensing-range estimation (BUILD_PLAN task 3.5).

``d_sense`` feeds the speed governor. The manifest gives the sensor's rated
effective range; in flight it is reduced by

* visibility (fog, smoke, dust): for a downward-looking part of a depth image
  the floor's expected range is known from the altitude, so the fraction of
  rays that return a valid depth, binned by expected range, measures how far
  the sensor can actually see ("valid-depth ratio vs range");
* clutter ahead: the free distance along the direction of travel (a narrow cone
  around it), so the drone never outruns the space it can see is empty.

SI units; sensor frame FLU (x along the optical axis).
"""
from __future__ import annotations

import itertools
import math
from collections import deque

import numpy as np

from .sensors import Extrinsics, RangeImage

VALID_FRACTION = 0.5     # visibility = range at which half the returns survive
BASE_VALID = 0.98        # valid-return fraction of the sensor in clear air (driver datasheet)
AHEAD_CONE_DEG = 8.0


class VisibilityEstimator:
    def __init__(self, rated_range: float, ext: Extrinsics, window_s: float = 1.0):
        self.rated = rated_range
        self.ext = ext
        self.window_s = window_s
        self._vis: deque[tuple[float, float]] = deque()
        self._ahead: deque[tuple[float, float]] = deque()
        self.d_vis = rated_range
        self.d_ahead = math.inf

    def update(self, frame: RangeImage, R_body: np.ndarray, height: float, v_dir_world: np.ndarray | None) -> None:
        t = frame.t
        Rw = R_body @ self.ext.R
        dirs_w = frame.dirs @ Rw.T
        r = frame.ranges
        # --- visibility from floor returns --------------------------------
        down = -dirs_w[:, 2]
        floor_rays = down > 0.15
        if frame.sensor_type == "depth_camera" and floor_rays.sum() > 20 and height > 0.3:
            r_exp = height / down[floor_rays]
            valid = np.isfinite(r[floor_rays])
            hit_obstacle = valid & (r[floor_rays] < 0.8 * r_exp)    # something closer than the floor
            use = ~hit_obstacle & (r_exp < frame.max_range)
            if use.sum() > 10:
                # Fit the two-way attenuation model  p_valid(r) = p0 exp(-2 r / V)  to the
                # valid-return fraction per expected-range bin, then report the range where
                # half the returns survive. A fit (not a threshold) also works when the fog is
                # thicker than the nearest floor the camera can see.
                bins = np.arange(0.5, frame.max_range + 0.5, 0.5)
                num = den = 0.0
                for a, b in itertools.pairwise(bins):
                    m = use & (r_exp >= a) & (r_exp < b)
                    n = int(m.sum())
                    if n < 3:
                        continue
                    f = float(np.clip(valid[m].mean(), 0.02, BASE_VALID))
                    rm = 0.5 * (a + b)
                    num += n * rm * -math.log(f / BASE_VALID)      # = n * 2 rm^2 / V  (weighted LSQ)
                    den += n * 2.0 * rm * rm
                inv_v = num / den if den > 0 else 0.0
                d_vis = self.rated if inv_v < 1e-4 else 0.5 * math.log(BASE_VALID / VALID_FRACTION) / inv_v
                self._vis.append((t, float(min(self.rated, d_vis))))
        # --- free distance ahead -------------------------------------------
        if v_dir_world is not None and np.linalg.norm(v_dir_world) > 1e-6:
            u = v_dir_world / np.linalg.norm(v_dir_world)
            cone = dirs_w @ u > math.cos(math.radians(AHEAD_CONE_DEG))
            if cone.any():
                rr = r[cone]
                rr = np.where(np.isfinite(rr), rr, frame.max_range)   # no return in clear air = free to max range
                self._ahead.append((t, float(np.quantile(rr, 0.1))))
        while self._vis and t - self._vis[0][0] > self.window_s:
            self._vis.popleft()
        while self._ahead and t - self._ahead[0][0] > 0.3:
            self._ahead.popleft()
        self.d_vis = float(np.median([d for _, d in self._vis])) if self._vis else self.rated
        self.d_ahead = min(d for _, d in self._ahead) if self._ahead else math.inf

    @property
    def d_sense(self) -> float:
        return float(min(self.rated, self.d_vis, self.d_ahead))
