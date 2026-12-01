"""Mapping: 2-D occupancy grid at flight altitude + ESDF + coverage (BUILD_PLAN 3.4).

The local map the planner checks collisions against is an occupancy grid of
the altitude band the drone flies in (walls, pillars and furniture are what it
can hit), built with log-odds from depth/LiDAR returns and free-space clearing
along each ray. The ESDF (Euclidean distance to the nearest occupied cell) is
recomputed from it on demand. A separate coverage grid records which floor
cells a detection camera has looked at, for search bookkeeping.

nvblox / Voxblox would replace this on a GPU companion (design doc); this is the
CPU fallback. World ENU, metres.
"""
from __future__ import annotations

import math

import numpy as np
from scipy import ndimage

L_FREE, L_OCC, L_MIN, L_MAX = -0.4, 0.85, -2.0, 3.5
OCC_T, FREE_T = 0.6, -0.4


class OccupancyGrid2D:
    def __init__(self, bounds: tuple[float, float, float, float], res: float = 0.2,
                 band: tuple[float, float] = (0.3, 2.6)):
        x0, y0, x1, y1 = bounds
        self.x0, self.y0, self.res = x0, y0, res
        self.nx, self.ny = int(math.ceil((x1 - x0) / res)), int(math.ceil((y1 - y0) / res))
        self.L = np.zeros((self.nx, self.ny), np.float32)
        self.band = band
        self._esdf: np.ndarray | None = None

    # --- indexing -----------------------------------------------------------
    def cell(self, xy) -> tuple[int, int]:
        return int((xy[0] - self.x0) / self.res), int((xy[1] - self.y0) / self.res)

    def cells(self, xy: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        return ((xy[:, 0] - self.x0) / self.res).astype(int), ((xy[:, 1] - self.y0) / self.res).astype(int)

    def center(self, i: int, j: int) -> np.ndarray:
        return np.array([self.x0 + (i + 0.5) * self.res, self.y0 + (j + 0.5) * self.res])

    def inside(self, i, j):
        return (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)

    # --- states ---------------------------------------------------------------
    @property
    def occupied(self) -> np.ndarray:
        return self.L > OCC_T

    @property
    def free(self) -> np.ndarray:
        return self.L < FREE_T

    @property
    def unknown(self) -> np.ndarray:
        return ~self.occupied & ~self.free

    # --- integration --------------------------------------------------------
    def integrate(self, origin: np.ndarray, points: np.ndarray, max_clear: float = 12.0) -> None:
        """Insert returns (world points) seen from ``origin``: endpoints in the band are
        occupied; cells along each ray's ground projection are free."""
        if len(points) == 0:
            return
        d = points - origin
        dist = np.linalg.norm(d[:, :2], axis=1)
        keep = dist > 0.05
        points, d, dist = points[keep], d[keep], dist[keep]
        clear = np.minimum(dist - self.res, max_clear)
        # free space: samples along the 2-D projection, stopping one cell short of the hit
        n = np.maximum(1, (clear / (0.5 * self.res)).astype(int))
        total = int(n.sum())
        if total:
            ray = np.repeat(np.arange(len(points)), n)
            frac = (np.arange(total) - np.repeat(np.cumsum(n) - n, n) + 0.5) / np.repeat(n, n)
            s = frac * np.repeat(clear, n)
            u = d[ray, :2] / dist[ray, None]
            xy = origin[:2] + u * s[:, None]
            i, j = self.cells(xy)
            ok = self.inside(i, j)
            lin = np.unique(i[ok] * self.ny + j[ok])
            self.L.ravel()[lin] = np.clip(self.L.ravel()[lin] + L_FREE, L_MIN, L_MAX)
        z = points[:, 2]
        hit = (z >= self.band[0]) & (z <= self.band[1])
        if hit.any():
            i, j = self.cells(points[hit, :2])
            ok = self.inside(i, j)
            lin = np.unique(i[ok] * self.ny + j[ok])
            self.L.ravel()[lin] = np.clip(self.L.ravel()[lin] + L_OCC - L_FREE, L_MIN, L_MAX)
        self._esdf = None

    # --- distance field -----------------------------------------------------
    def esdf(self) -> np.ndarray:
        if self._esdf is None:
            occ = self.occupied
            self._esdf = ndimage.distance_transform_edt(~occ) * self.res if occ.any() else \
                np.full(occ.shape, 1e3, np.float32)
        return self._esdf

    def distance_at(self, xy: np.ndarray) -> np.ndarray:
        xy = np.atleast_2d(xy)
        i, j = self.cells(xy)
        out = np.zeros(len(xy))
        ok = self.inside(i, j)
        out[ok] = self.esdf()[i[ok], j[ok]]
        return out


class CoverageGrid:
    """Floor cells already looked at by a detection camera (search bookkeeping)."""

    def __init__(self, bounds, res: float = 1.0):
        x0, y0, x1, y1 = bounds
        self.x0, self.y0, self.res = x0, y0, res
        self.nx, self.ny = int(math.ceil((x1 - x0) / res)), int(math.ceil((y1 - y0) / res))
        self.seen = np.zeros((self.nx, self.ny), bool)

    def mark(self, ground_points: np.ndarray) -> None:
        if len(ground_points) == 0:
            return
        i = ((ground_points[:, 0] - self.x0) / self.res).astype(int)
        j = ((ground_points[:, 1] - self.y0) / self.res).astype(int)
        ok = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)
        self.seen[i[ok], j[ok]] = True

    def fraction(self, mask: np.ndarray | None = None) -> float:
        if mask is None:
            return float(self.seen.mean())
        return float(self.seen[mask].mean()) if mask.any() else 1.0
