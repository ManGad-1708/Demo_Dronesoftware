"""Perception-driven navigation: map, plan, fly, replan (BUILD_PLAN 3.4-3.7).

The Navigator owns the loop the mission layer uses to move around:

  every cycle: read sensors -> update the map and live d_sense -> governor
               -> time-scaled trajectory reference -> Pilot (controller + RA)
  every 0.5 s: re-check the rest of the path against the ESDF; blocked -> brake, replan

The speed governor acts on the trajectory clock: when the live v_max drops
below the planned speed (fog, clutter ahead, estimator trouble), the reference
is slowed down instead of the drone being yanked back to it.
World ENU, body FLU, SI units.
"""
from __future__ import annotations

import math
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np

from .control import Reference, yaw_of
from .discovery import CapabilityManifest
from .governor import D_MARGIN, speed_limit
from .mapping import OccupancyGrid2D
from .onboarding import planning_accel
from .perception import VisibilityEstimator
from .pilot import Pilot
from .planning import GridPlanner, frontiers, select_frontier
from .sensors import extrinsics_for, to_world_points
from .trajectory import BrakeProfile, Limits, Trajectory
from .vehicle_model import VehicleModel

CHECK_PERIOD = 0.25
BLACKLIST_TTL = 45.0     # s
TIGHT_SPEED = 1.0        # m/s through tight passages
POSE_HISTORY_S = 1.0


def _remaining_on_segment(traj: Trajectory, t: float, p: np.ndarray) -> float:
    """Distance left to the end of the straight segment being flown at trajectory time t."""
    for seg in traj.segments:
        if seg.t0 <= t < seg.t0 + seg.duration:
            return float(np.linalg.norm(seg.p1[:2] - p[:2]))
    return 0.0


@dataclass
class NavStatus:
    result: str                       # arrived | blocked | unreachable | interrupted | fault
    detail: str = ""


@dataclass
class NavStats:
    replans: int = 0
    v_limit_log: list[tuple[float, float, float]] = field(default_factory=list)   # (t, v_limit, d_sense)


class Navigator:
    def __init__(self, fi, pilot: Pilot, manifest: CapabilityManifest, vm: VehicleModel, high_speed: bool,
                 grid: OccupancyGrid2D, r_safe: float, altitude: float, region_mask: np.ndarray | None = None,
                 r_tight: float | None = None):
        self.fi, self.pilot, self.manifest, self.vm = fi, pilot, manifest, vm
        self.high_speed = high_speed
        self.grid = grid
        self.planner = GridPlanner(grid, r_safe)
        self.r_safe = r_safe
        self.r_tight = r_tight if r_tight is not None else r_safe
        self.alt = altitude
        self.region_mask = region_mask
        self.static_limit = speed_limit(vm, high_speed)
        obs = manifest.obstacle_sensor
        self.range_type = "depth_camera" if any(s["type"] == "depth_camera" for s in manifest.sensors) else "lidar_3d"
        self.range_ext = extrinsics_for(manifest, self.range_type)
        self.vis = VisibilityEstimator(manifest.d_sense_m, self.range_ext) if obs else None
        self.frame_hooks: list[Callable[[dict, object], None]] = []
        self.interrupt: str | None = None
        self.stats = NavStats()
        self.blacklist: list[np.ndarray] = []
        self.deadline: float | None = None
        self._poses: deque = deque()

    # ------------------------------------------------------------------ perception
    def pose_at(self, t: float):
        """State estimate closest to time ``t`` (frames are stamped at capture and arrive
        after their latency: they must be placed with the pose they were taken from)."""
        best = self.pilot.state
        for st in reversed(self._poses):
            if abs(st.t - t) < abs(best.t - t):
                best = st
            if st.t < t - 0.05:
                break
        return best

    def perceive(self) -> dict:
        frames = self.fi.read_sensors() if hasattr(self.fi, "read_sensors") else {}
        s = self.pilot.state
        self._poses.append(s)
        while self._poses and s.t - self._poses[0].t > POSE_HISTORY_S:
            self._poses.popleft()
        for key in ("depth", "lidar"):
            for fr in frames.get(key, []):
                ps = self.pose_at(fr.t)
                pts = to_world_points(fr, self.range_ext, ps.p, ps.R)
                origin = ps.p + ps.R @ self.range_ext.pos
                self.grid.integrate(origin, pts)
                if self.vis is not None:
                    v = ps.v.copy()
                    v[2] = 0.0
                    heading = v if np.linalg.norm(v) > 0.3 else ps.R[:, 0] * np.array([1, 1, 0])
                    self.vis.update(fr, ps.R, ps.p[2], heading)
        for hook in self.frame_hooks:
            hook(frames, s)
        return frames

    def v_limit(self, remaining: float | None = None) -> float:
        """Live governor speed limit. An obstacle ahead only limits speed if it is closer
        than where the current straight segment ends (plus margin and vehicle radius):
        the trajectory stops before anything farther away."""
        d = None
        if self.vis is not None:
            d = min(self.vis.rated, self.vis.d_vis)
            ahead = self.vis.d_ahead
            if remaining is None or ahead < remaining + D_MARGIN + self.r_safe:
                d = min(d, ahead)
        lim = speed_limit(self.vm, self.high_speed, d_sense=d).v_max
        lim = min(lim, self.static_limit.v_max)
        if not self.pilot.state.healthy:
            lim = min(lim, 0.5)
        self.stats.v_limit_log.append((self.pilot.state.t, lim, d if d is not None else math.nan))
        return lim

    def limits(self) -> Limits:
        return Limits(v_h=0.95 * self.static_limit.v_max, a_h=planning_accel(self.vm), v_v=1.0,
                      a_v=min(1.0, 0.5 * self.vm.a_max_up))

    # ------------------------------------------------------------------ flying
    def _cycle(self, ref: Reference) -> None:
        self.pilot.cycle(ref)
        self.perceive()

    def hover(self, seconds: float, p=None, yaw: float | None = None) -> None:
        s = self.pilot.state
        ref = Reference(p=np.asarray(p if p is not None else s.p, float).copy(),
                        yaw=yaw_of(s.R) if yaw is None else yaw)
        for _ in range(int(round(seconds / self.fi.companion_dt))):
            self._cycle(ref)

    def brake(self) -> None:
        s = self.pilot.state
        v = s.v.copy()
        if np.linalg.norm(v) < 0.1:
            return
        prof = BrakeProfile(s.p.copy(), v, planning_accel(self.vm), yaw_of(s.R))
        t0 = s.t
        while self.pilot.state.t - t0 < prof.duration + 0.5:
            smp = prof.sample(self.pilot.state.t - t0)
            self._cycle(Reference(p=smp.p, v=smp.v, a=smp.a, yaw=smp.yaw))

    def follow(self, traj: Trajectory, path_xy: list[np.ndarray] | None = None, settle: float = 0.5,
               r_check: float | None = None) -> NavStatus:
        pl, dt = self.pilot, self.fi.companion_dt
        tau, s = 0.0, 1.0
        lead = pl.accel_lead if np.linalg.norm(traj.sample(0.0).v) < 1e-6 else 0.0
        end = traj.duration + lead + settle
        next_check = pl.state.t + CHECK_PERIOD
        stalled_since = None
        while tau < end:
            if pl.ra.tripped is not None:
                return NavStatus("fault", pl.ra.tripped.reason)
            why = self.interrupt or ("time budget" if self.deadline is not None and pl.state.t > self.deadline else None)
            if why:
                # cut short mid-flight: come to rest first, so whatever runs next starts
                # from a hover rather than chasing a drone that is still moving
                self.brake()
                return NavStatus("interrupted", why)
            cur = traj.sample(tau - lead)
            v_lim = self.v_limit(_remaining_on_segment(traj, tau - lead, cur.p))
            sp = float(np.linalg.norm(cur.v[:2]))
            target = 1.0 if sp < 1e-3 else min(1.0, 0.95 * v_lim / sp)
            s += float(np.clip(target - s, -2.0 * dt, 1.0 * dt))
            s = max(s, 0.0)
            # watchdog: the governor holding the reference still for long means the way
            # ahead is not as the plan assumed: hand back to the planner
            if sp > 1e-3 and s < 0.05:
                stalled_since = stalled_since if stalled_since is not None else pl.state.t
                if pl.state.t - stalled_since > 3.0:
                    return NavStatus("blocked", "governor stalled the trajectory")
            else:
                stalled_since = None
            ref = Reference(p=cur.p, v=cur.v * s, a=traj.sample(tau).a * s * s, yaw=cur.yaw, v_limit=v_lim)
            self._cycle(ref)
            tau += s * dt
            if pl.state.t >= next_check and path_xy is not None:
                next_check = pl.state.t + CHECK_PERIOD
                if not self._rest_clear(traj, tau, r_check):
                    return NavStatus("blocked", "new obstacle on the path")
        return NavStatus("arrived")

    def _rest_clear(self, traj: Trajectory, tau: float, r_check: float | None = None) -> bool:
        ts = np.arange(tau, traj.duration, 0.1)
        if len(ts) == 0:
            return True
        pts = np.array([traj.sample(t).p[:2] for t in ts])
        here = self.pilot.state.p[:2]
        far = np.linalg.norm(pts - here, axis=1) > 0.6        # ignore where we already are
        r = 0.8 * self.r_safe if r_check is None else r_check
        return self.planner.path_clear(pts[far], r) if far.any() else True

    def goto(self, goal_xy, max_replans: int = 8, yaw_mode: str = "velocity") -> NavStatus:
        goal_xy = np.asarray(goal_xy, float)[:2]
        for _ in range(max_replans + 1):
            if np.linalg.norm(self.pilot.state.v[:2]) > 0.3:
                self.brake()                   # plans start from rest
            s = self.pilot.state
            plan = self.planner.plan(s.p[:2], goal_xy)
            tight = False
            if not plan.ok and self.r_tight < self.r_safe:
                # tight-passage mode: a doorway the noisy map shows narrower than the normal
                # clearance; squeeze through with less clearance at walking pace
                plan = self.planner.plan(s.p[:2], goal_xy, r_block=self.r_tight)
                tight = plan.ok
            if not plan.ok:
                return NavStatus("unreachable", "no path on the current map")
            wps = [np.array([s.p[0], s.p[1], self.alt])] + [np.array([w[0], w[1], self.alt]) for w in plan.waypoints[1:]]
            if len(wps) < 2 or np.linalg.norm(wps[-1][:2] - s.p[:2]) < 0.3:
                return NavStatus("arrived")
            lim = self.limits()
            if tight:
                lim = Limits(v_h=min(lim.v_h, TIGHT_SPEED), a_h=lim.a_h, v_v=lim.v_v, a_v=lim.a_v)
            traj = Trajectory(wps, lim, yaw_mode=yaw_mode, yaw0=yaw_of(s.R))
            st = self.follow(traj, plan.waypoints, r_check=0.8 * (self.r_tight if tight else self.r_safe))
            if st.result != "blocked":
                return st
            self.stats.replans += 1
            self.brake()
        return NavStatus("blocked", "replan limit reached")

    def takeoff(self, alt: float | None = None) -> None:
        alt = self.alt if alt is None else alt
        pl = self.pilot
        self.fi.arm()
        pl.z_ground = float(pl.state.p[2])
        p0 = pl.state.p.copy()
        traj = Trajectory([p0, p0 + np.array([0, 0, alt - p0[2]])], Limits(1.0, 1.0, 1.0, 1.0), yaw0=yaw_of(pl.state.R))
        self.follow(traj)

    def look_around(self, yaw_rate: float = 0.8) -> None:
        """Spin in place once so a forward-only sensor maps the surroundings."""
        s = self.pilot.state
        p, y0 = s.p.copy(), yaw_of(s.R)
        n = int(2 * math.pi / yaw_rate / self.fi.companion_dt)
        for k in range(n):
            self._cycle(Reference(p=p, yaw=y0 + yaw_rate * k * self.fi.companion_dt))

    def explore(self, time_budget: float, on_target: Callable[[], None] | None = None,
                min_frontier: int = 4) -> dict:
        """Frontier exploration of ``region_mask`` until nothing is left or time runs out."""
        t0 = self.pilot.state.t
        visited = 0
        outer_deadline = self.deadline
        self.deadline = t0 + time_budget if outer_deadline is None else min(outer_deadline, t0 + time_budget)
        try:
            while self.pilot.state.t < self.deadline:
                if self.interrupt:
                    return {"result": "interrupted", "targets": visited}
                s = self.pilot.state
                # blacklist entries expire: the map keeps improving, a doorway that looked
                # closed from far away may be open now
                self.blacklist = [b for b in self.blacklist if s.t - b[2] < BLACKLIST_TTL]
                fr = frontiers(self.grid, self.r_safe, self.region_mask, min_frontier)
                f = select_frontier(fr, s.p[:2], self.static_limit.v_max, self.blacklist, yaw_of(s.R))
                if f is None:
                    if fr and self.blacklist:          # only blacklisted ones left: retry them once
                        self.blacklist = []
                        if self.range_type == "depth_camera":
                            self.look_around()
                        continue
                    return {"result": "complete", "targets": visited}
                st = self.goto(f.target)
                if st.result in ("unreachable", "blocked"):
                    self.blacklist.append(np.array([f.target[0], f.target[1], self.pilot.state.t]))
                    continue
                if st.result == "interrupted" and st.detail == "time budget":
                    break
                if st.result in ("fault", "interrupted"):
                    return {"result": st.result, "targets": visited, "detail": st.detail}
                visited += 1
                if on_target:
                    on_target()
                if self.range_type == "depth_camera":
                    self.look_around()
            return {"result": "time", "targets": visited}
        finally:
            self.deadline = outer_deadline
