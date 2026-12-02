"""Path planning on the occupancy grid / ESDF (BUILD_PLAN 3.6, 3.7).

* A* on an 8-connected grid: cells closer to an obstacle than the safety radius
  are blocked, cells near obstacles cost more, unknown cells are allowed but
  cost more (optimistic planning; the path is re-checked as the map fills in)
* line-of-sight shortcutting against the ESDF, so trajectories have few corners
* frontier extraction and selection by information gain per second of flight
  (FUEL-style utility, greatly simplified)

This replaces the plan's EGO-Planner-style optimiser with a simpler,
dependency-free planner; the governor and the replanning check keep it safe.
World ENU, metres.
"""
from __future__ import annotations

import heapq
import itertools
import math
from dataclasses import dataclass

import numpy as np
from scipy import ndimage

from .mapping import OccupancyGrid2D

SQRT2 = math.sqrt(2.0)
NEIGHBOURS = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
              (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2)]


def vehicle_radius(descriptor: dict | None) -> float:
    """Collision radius from the Drone Descriptor: explicit ``radius_m``, else about
    1.5 x the prop diameter (rotor circle + prop tips), else a conservative 0.5 m."""
    af = (descriptor or {}).get("airframe", {}) or {}
    if af.get("radius_m"):
        return float(af["radius_m"])
    if af.get("prop_diameter_in"):
        return 1.5 * float(af["prop_diameter_in"]) * 0.0254
    return 0.5


@dataclass
class PlanResult:
    waypoints: list[np.ndarray]      # 2-D, shortcut
    raw_cells: list[tuple[int, int]]
    length: float
    ok: bool


class GridPlanner:
    def __init__(self, grid: OccupancyGrid2D, r_safe: float, r_pref: float | None = None,
                 unknown_cost: float = 1.5):
        self.g = grid
        self.r_safe = r_safe
        self.r_pref = r_pref if r_pref is not None else r_safe + 0.6
        self.unknown_cost = unknown_cost

    def _cost_map(self, r_block: float) -> tuple[np.ndarray, np.ndarray]:
        esdf = self.g.esdf()
        blocked = esdf < r_block
        cost = np.ones_like(esdf, dtype=np.float64)
        near = (esdf < self.r_pref) & ~blocked
        cost[near] += 3.0 * (self.r_pref - np.maximum(esdf[near], self.r_safe)) / (self.r_pref - self.r_safe)
        tight = (esdf < self.r_safe) & ~blocked           # only passable in tight-passage mode
        cost[tight] += 20.0
        cost[self.g.unknown] *= self.unknown_cost
        return cost, blocked

    def plan(self, start_xy, goal_xy, max_expansions: int = 200_000, r_block: float | None = None) -> PlanResult:
        """``r_block`` < r_safe allows squeezing through passages narrower than the normal
        clearance; costs and shortcuts still keep the normal clearance wherever it exists."""
        g = self.g
        r_block = self.r_safe if r_block is None else r_block
        cost, blocked = self._cost_map(r_block)
        s, t = g.cell(start_xy), g.cell(goal_xy)
        if not (g.inside(*s) and g.inside(*t)):
            return PlanResult([], [], math.inf, False)
        # we are here already: let the search leave, even from inside the inflated zone
        # next to a wall (through cells with at least half the safety clearance)
        esdf = g.esdf()
        r = math.ceil(1.0 / g.res)
        i0, i1, j0, j1 = max(0, s[0] - r), min(g.nx, s[0] + r + 1), max(0, s[1] - r), min(g.ny, s[1] + r + 1)
        win = blocked[i0:i1, j0:j1]
        win[esdf[i0:i1, j0:j1] >= 0.5 * r_block] = False
        blocked[s] = False
        if blocked[t]:
            t = self._nearest_open(t, blocked)
            if t is None:
                return PlanResult([], [], math.inf, False)
        h = lambda c: math.hypot(c[0] - t[0], c[1] - t[1])
        openq = [(h(s), 0.0, s)]
        came: dict[tuple[int, int], tuple[int, int]] = {}
        best = {s: 0.0}
        n = 0
        while openq and n < max_expansions:
            _, gc, c = heapq.heappop(openq)
            if c == t:
                break
            if gc > best.get(c, math.inf):
                continue
            n += 1
            for di, dj, step in NEIGHBOURS:
                nb = (c[0] + di, c[1] + dj)
                if not (0 <= nb[0] < g.nx and 0 <= nb[1] < g.ny) or blocked[nb]:
                    continue
                ng = gc + step * cost[nb]
                if ng < best.get(nb, math.inf):
                    best[nb] = ng
                    came[nb] = c
                    heapq.heappush(openq, (ng + h(nb), ng, nb))
        if t not in best:
            return PlanResult([], [], math.inf, False)
        cells = [t]
        while cells[-1] != s:
            cells.append(came[cells[-1]])
        cells.reverse()
        pts = [np.asarray(start_xy, float)[:2]] + [g.center(*c) for c in cells[1:-1]] + [g.center(*t)]
        wps = self.shortcut(pts)
        length = float(sum(np.linalg.norm(b - a) for a, b in itertools.pairwise(wps)))
        return PlanResult(wps, cells, length, True)

    def _nearest_open(self, c, blocked):
        free_idx = np.argwhere(~blocked)
        if len(free_idx) == 0:
            return None
        k = int(np.argmin(np.hypot(free_idx[:, 0] - c[0], free_idx[:, 1] - c[1])))
        return tuple(int(x) for x in free_idx[k])

    def segment_clear(self, a, b, r: float | None = None) -> bool:
        r = self.r_safe if r is None else r
        n = max(2, int(np.linalg.norm(np.asarray(b) - np.asarray(a)) / (0.5 * self.g.res)))
        pts = np.linspace(a, b, n)
        return bool(np.all(self.g.distance_at(pts) >= r))

    def shortcut(self, pts: list[np.ndarray]) -> list[np.ndarray]:
        """Line-of-sight shortcutting. A shortcut may not come closer to obstacles than
        the searched path itself did over that stretch (capped at r_safe), so clearance
        is kept wherever the path had it and only lowered where the path was tight."""
        clear = self.g.distance_at(np.array(pts))
        out = [pts[0]]
        i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1:
                r_req = min(self.r_safe, float(clear[i:j + 1].min())) - 1e-6
                if self.segment_clear(pts[i], pts[j], r_req):
                    break
                j -= 1
            out.append(pts[j])
            i = j
        return out

    def path_clear(self, pts_xy: np.ndarray, r: float | None = None) -> bool:
        r = self.r_safe if r is None else r
        return bool(np.all(self.g.distance_at(pts_xy) >= r))


# --------------------------------------------------------------------------- frontiers
@dataclass
class Frontier:
    target: np.ndarray       # reachable free cell centre to fly to
    size: int                # number of frontier cells (information proxy)
    centroid: np.ndarray


def frontiers(grid: OccupancyGrid2D, r_safe: float, region_mask: np.ndarray | None = None,
              min_size: int = 4) -> list[Frontier]:
    free, unknown = grid.free, grid.unknown
    nb_unknown = np.zeros_like(free)
    nb_unknown[1:, :] |= unknown[:-1, :]
    nb_unknown[:-1, :] |= unknown[1:, :]
    nb_unknown[:, 1:] |= unknown[:, :-1]
    nb_unknown[:, :-1] |= unknown[:, 1:]
    front = free & nb_unknown
    if region_mask is not None:
        front &= region_mask
    labels, n = ndimage.label(front, structure=np.ones((3, 3)))
    if n == 0:
        return []
    esdf = grid.esdf()
    out = []
    for k in range(1, n + 1):
        idx = np.argwhere(labels == k)
        if len(idx) < min_size:
            continue
        c = idx.mean(axis=0)
        # target: the cluster cell nearest its centroid that the drone fits into,
        # else the free cell nearest the centroid with enough clearance
        ok = idx[esdf[idx[:, 0], idx[:, 1]] >= r_safe]
        if len(ok) == 0:
            cand = np.argwhere(free & (esdf >= r_safe))
            if len(cand) == 0:
                continue
            d = np.hypot(cand[:, 0] - c[0], cand[:, 1] - c[1])
            if d.min() * grid.res > 2.0:
                continue
            tgt = cand[int(np.argmin(d))]
        else:
            tgt = ok[int(np.argmin(np.hypot(ok[:, 0] - c[0], ok[:, 1] - c[1])))]
        out.append(Frontier(grid.center(*tgt), len(idx), grid.center(*np.round(c).astype(int))))
    return out


def select_frontier(fronts: list[Frontier], pos_xy: np.ndarray, v_max: float, blacklist: list[np.ndarray],
                    yaw: float | None = None, yaw_rate: float = 1.0) -> Frontier | None:
    """Information gain per second: frontier size / (flight time + turn time)."""
    best, best_u = None, -1.0
    for f in fronts:
        if any(np.linalg.norm(f.target - np.asarray(b)[:2]) < 1.0 for b in blacklist):
            continue
        d = float(np.linalg.norm(f.target - pos_xy))
        turn = 0.0
        if yaw is not None and d > 0.3:
            turn = abs((math.atan2(*(f.target - pos_xy)[::-1]) - yaw + math.pi) % (2 * math.pi) - math.pi) / yaw_rate
        u = f.size / (d / max(v_max, 0.3) + turn + 1.0)
        if u > best_u:
            best, best_u = f, u
    return best
