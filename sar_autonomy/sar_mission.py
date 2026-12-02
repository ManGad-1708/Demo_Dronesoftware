"""Search-and-rescue mission: behaviour tree + always-on monitors (BUILD_PLAN 4.3, 4.4).

Tree (re-ticked after every action; the selector tries branches top-down, so a
monitor's branch pre-empts the search as soon as its flag is set):

    mission = Sequence[ preflight fingerprint, takeoff,
              Selector[ operator override  -> handle command
                        estimator/RA fault -> hold, land, report
                        battery low        -> return home, land
                        datalink lost long -> fly towards home until the link is back
                        candidate victim   -> re-observe from a second viewpoint, confirm
                        search not done    -> next frontier (indoor) / next coverage leg (outdoor)
                        otherwise          -> return home, land ] ]

Monitors run every control cycle (Navigator frame hook). When one fires it
sets a blackboard flag and interrupts the running navigation action, so the
tree reacts within one cycle of the action returning. Detections are
geolocated, tracked and reported to the ground station as soon as confirmed.
World ENU, SI units.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from . import bt
from .control import Reference, yaw_of
from .discovery import CapabilityManifest, gate_missions
from .gcs import GroundStation
from .governor import speed_limit
from .mapping import CoverageGrid, OccupancyGrid2D
from .missions import track_spacing
from .navigation import Navigator
from .onboarding import fingerprint
from .perception_sar import (
    ThermalPersonDetector,
    VictimTracker,
    geolocate,
    geolocate_depth,
)
from .pilot import Pilot
from .planning import vehicle_radius
from .sensors import extrinsics_for, to_world_points
from .trajectory import Limits, Trajectory
from .vehicle_model import VehicleModel

RGB_GEOLOCATE_RANGE = 8.0      # m
MAX_VICTIM_HEIGHT = 1.0        # m: people needing rescue are lying or sitting; a "person" on a wall is not one


@dataclass
class SarConfig:
    mode: str                                  # "indoor" | "outdoor"
    search_bounds: tuple[float, float, float, float]
    home: tuple[float, float]
    altitude: float
    time_budget: float = 600.0
    battery_reserve: float = 0.20              # fraction of capacity kept for landing + margin
    link_loss_continue_s: float = 60.0         # keep searching this long without a link
    entry: tuple[float, float] | None = None   # indoor: a point just inside the entrance
    preflight: bool = True
    map_res: float = 0.2


@dataclass
class SarResult:
    outcome: str
    confirmed: list[dict] = field(default_factory=list)
    events: list[dict] = field(default_factory=list)
    duration_s: float = 0.0
    trips: list[str] = field(default_factory=list)
    fingerprint: dict | None = None
    coverage: float = 0.0


class SarMission:
    def __init__(self, fi, manifest: CapabilityManifest, vm: VehicleModel, descriptor: dict, cfg: SarConfig,
                 gcs: GroundStation | None = None):
        self.fi, self.m, self.vm, self.desc, self.cfg = fi, manifest, vm, descriptor, cfg
        self.gcs = gcs or GroundStation()
        self.high_speed = gate_missions(manifest, vm.thrust_to_weight)["high_speed"]["allowed"]
        self.limit = speed_limit(vm, self.high_speed)
        self.pilot = Pilot(fi, vm, v_max=self.limit.v_max)
        self.pilot.limit_speed = True
        x0, y0, x1, y1 = cfg.search_bounds
        hx, hy = cfg.home
        pad = 8.0
        gb = (min(x0, hx) - pad, min(y0, hy) - pad, max(x1, hx) + pad, max(y1, hy) + pad)
        # the planning map holds what the drone can hit at its flight altitude; lower objects
        # (furniture it flies over) go into a separate map used to pick safe landing spots
        band = (cfg.altitude - 0.25, 2.6) if cfg.mode == "indoor" else (cfg.altitude - 4.0, cfg.altitude + 4.0)
        self.grid = OccupancyGrid2D(gb, res=cfg.map_res, band=band)
        self.low_grid = OccupancyGrid2D(gb, res=cfg.map_res, band=(0.05, band[0]))
        self.breadcrumbs: list[np.ndarray] = []
        ii, jj = np.meshgrid(np.arange(self.grid.nx), np.arange(self.grid.ny), indexing="ij")
        cx, cy = self.grid.x0 + (ii + 0.5) * self.grid.res, self.grid.y0 + (jj + 0.5) * self.grid.res
        self.region = (cx > x0) & (cx < x1) & (cy > y0) & (cy < y1)
        radius = vehicle_radius(descriptor)
        self.r_safe = radius + 0.3
        self.nav = Navigator(fi, self.pilot, manifest, vm, self.high_speed, self.grid, self.r_safe,
                             cfg.altitude, self.region,
                             r_tight=radius + 0.15)   # the map errs wide at door edges (see BUILD_PLAN §12)
        self.radius = radius
        self.coverage = CoverageGrid(cfg.search_bounds, res=1.0)
        self.tracker = VictimTracker(min_conf=0.6)
        self.thermal_det = ThermalPersonDetector()
        self.ext_thermal = extrinsics_for(manifest, "thermal")
        self.ext_rgb = extrinsics_for(manifest, "depth_camera")
        rgb = next((s for s in manifest.sensors if s["type"] == "rgb_camera" and s.get("hfov_deg")), None)
        self.rig_rgb_fov = (rgb["hfov_deg"], 0.66 * rgb["hfov_deg"]) if rgb else None
        self.bb: dict = {"flags": set(), "legs": None, "leg_i": 0, "search_done": False, "done": False}
        self.p_hover_w: float | None = None
        self.depth_hist: list = []
        self.link_lost_at: float | None = None
        self.t0 = self.pilot.state.t
        self.nav.frame_hooks.append(self._hook)

    # ------------------------------------------------------------------ per-cycle hook
    def _hook(self, frames: dict, s) -> None:
        t = s.t
        self.gcs.track_path(s.p)
        if self.pilot.airborne and s.p[2] > 0.5 * self.cfg.altitude and (
                not self.breadcrumbs or np.linalg.norm(s.p[:2] - self.breadcrumbs[-1][:2]) > 0.5):
            self.breadcrumbs.append(s.p.copy())              # a trail known to be passable
        for key in ("depth", "lidar"):
            for fr in frames.get(key, []):
                ps = self.nav.pose_at(fr.t)
                self.low_grid.integrate(ps.p + ps.R @ self.nav.range_ext.pos,
                                        to_world_points(fr, self.nav.range_ext, ps.p, ps.R))
        for img in frames.get("thermal", []):
            ps = self.nav.pose_at(img.t)               # pose when the image was taken
            h = max(ps.p[2], 1.0)
            for det in self.thermal_det.detect(img, h):
                p = geolocate(det, self.ext_thermal, ps.p, ps.R)
                if p is None or not self._in_area(p):
                    continue
                c0, r0, c1, r1 = (int(v) for v in det.bbox)
                crop = img.temps[max(0, r0 - 3):r1 + 3, max(0, c0 - 3):c1 + 3]
                self.tracker.add(p, det.confidence, ps.p.copy(), "thermal", t, crop)
            self._mark_coverage(img.hfov_deg, img.vfov_deg, self.ext_thermal, ps)
        for fr in frames.get("depth", []):
            self.depth_hist.append(fr)
            if len(self.depth_hist) > 10:
                self.depth_hist.pop(0)
        for dets in frames.get("rgb", []):
            if dets is not None and self.rig_rgb_fov is not None:
                self._mark_coverage(*self.rig_rgb_fov, self.ext_rgb, s, max_range=12.0)
            for det in dets:
                ps = self.nav.pose_at(det.t)
                p = None
                p_floor = geolocate(det, self.ext_rgb, ps.p, ps.R)
                dep = min(self.depth_hist, key=lambda f: abs(f.t - det.t)) if self.depth_hist else None
                if dep is not None and abs(dep.t - det.t) < 0.04:     # the aligned depth frame
                    dps = self.nav.pose_at(dep.t)
                    p = geolocate_depth(det, dep, self.ext_rgb, self.ext_rgb, dps.p, dps.R)
                    # someone lying on the floor gives the same point both ways; if depth hits
                    # something much nearer (a door frame in front of them), the view is ambiguous
                    if p is not None and p_floor is not None:
                        rng_f = float(np.linalg.norm(p_floor - ps.p))
                        if np.linalg.norm(p[:2] - p_floor[:2]) > max(0.8, 0.15 * rng_f):
                            continue
                if p is None:
                    p = p_floor
                if p is None or not self._in_area(p) or p[2] > MAX_VICTIM_HEIGHT:
                    continue
                rng = float(np.linalg.norm(p - ps.p))
                if rng > RGB_GEOLOCATE_RANGE:      # floor-plane fixes at shallow angles are poor
                    continue
                self.tracker.add(p, det.confidence, ps.p.copy(), "rgb", t, weight=1.0 / max(rng, 1.0) ** 2)
        for tr in self.tracker.confirmed():
            if not tr.reported:
                tr.reported = True
                self.gcs.report(t, tr, tr.crop)
        self._monitors(s)

    def _in_area(self, p) -> bool:
        x0, y0, x1, y1 = self.cfg.search_bounds
        return x0 - 1 <= p[0] <= x1 + 1 and y0 - 1 <= p[1] <= y1 + 1

    def _mark_coverage(self, hfov, vfov, ext, s, max_range: float = 200.0) -> None:
        """Mark floor cells inside the camera footprint (up to ``max_range``) and, indoors,
        in line of sight on the map, as looked at."""
        o, Rw = ext.to_world(s.p, s.R)
        hs, vs = math.tan(math.radians(hfov) / 2), math.tan(math.radians(vfov) / 2)
        pts = []
        for a in np.linspace(-hs, hs, 9):
            for b in np.linspace(-vs, vs, 6):
                d = Rw @ np.array([1.0, a, b])
                d /= np.linalg.norm(d)
                if d[2] < -1e-3:
                    rng = min(-o[2] / d[2], max_range)
                    for f in np.linspace(0.2, 1.0, 5):
                        pts.append(o + d * rng * f)
        if not pts:
            return
        P = np.array(pts)
        if self.cfg.mode == "indoor":
            occ = self.grid.occupied
            keep = []
            for q in P:                       # stop at walls the map knows about
                n = max(2, int(np.linalg.norm(q[:2] - o[:2]) / self.grid.res))
                xy = np.linspace(o[:2], q[:2], n)
                i, j = self.grid.cells(xy)
                ok = self.grid.inside(i, j)
                keep.append(not occ[i[ok], j[ok]].any())
            P = P[np.array(keep, bool)]
        self.coverage.mark(P)

    # ------------------------------------------------------------------ monitors
    def _flag(self, name: str, why: str) -> None:
        if name not in self.bb["flags"]:
            self.bb["flags"].add(name)
            self.gcs.log(self.pilot.state.t, "monitor", why)
        self.nav.interrupt = name

    def energy_to_home_wh(self, s) -> float:
        p = self.p_hover_w or self.fi.battery()["power_w"]
        dist = 1.5 * float(np.linalg.norm(s.p[:2] - np.array(self.cfg.home)))
        t = dist / max(0.6 * self.limit.v_max, 1.0) + s.p[2] / 0.5 + 30.0
        return 1.3 * p * t / 3600.0

    def _monitors(self, s) -> None:
        t = s.t
        if hasattr(self.fi, "battery"):
            b = self.fi.battery()
            if self.pilot.airborne and np.linalg.norm(s.v) < 0.5:
                self.p_hover_w = b["power_w"] if self.p_hover_w is None else 0.98 * self.p_hover_w + 0.02 * b["power_w"]
            remaining = b["remaining"] * b["capacity_wh"]
            if (self.pilot.airborne and "battery" not in self.bb["flags"]
                    and remaining <= self.energy_to_home_wh(s) + self.cfg.battery_reserve * b["capacity_wh"]):
                self._flag("battery", f"battery {b['remaining']:.0%}: returning home "
                                      f"(needs {self.energy_to_home_wh(s):.1f} Wh + reserve)")
        link = self.fi.datalink_ok() if hasattr(self.fi, "datalink_ok") else True
        self.gcs.link_up = link
        if not link:
            if self.link_lost_at is None:
                self.link_lost_at = t
                self.gcs.log(t, "monitor", "datalink lost: continuing autonomously, storing detections")
            elif t - self.link_lost_at > self.cfg.link_loss_continue_s and "link" not in self.bb["flags"]:
                self._flag("link", f"no datalink for {self.cfg.link_loss_continue_s:.0f} s: returning to regain it")
        elif self.link_lost_at is not None:
            self.gcs.log(t, "monitor", "datalink restored")
            self.link_lost_at = None
            if "link" in self.bb["flags"]:
                self.bb["flags"].discard("link")
                self.nav.interrupt = "link_restored"
        if self.pilot.ra.tripped is not None and "fault" not in self.bb["flags"]:
            self._flag("fault", f"runtime assurance: {self.pilot.ra.tripped.reason}")
        cmd = self.gcs.poll(t)
        if cmd is not None:
            self.bb["op"] = cmd
            self._flag("operator", f"operator: {cmd.kind}" + (f" {cmd.target}" if cmd.target else ""))
        if self.pilot.state.t - self.t0 > self.cfg.time_budget and not self.bb["search_done"]:
            self.bb["search_done"] = True
            self.gcs.log(t, "mission", "search time budget used")

    # ------------------------------------------------------------------ actions
    def _clear_interrupt(self):
        self.nav.interrupt = None

    def a_preflight(self, bb) -> str:
        if bb.get("preflight_done"):
            return bt.SUCCESS
        bb["preflight_done"] = True
        if not self.cfg.preflight:
            return bt.SUCCESS
        fp = fingerprint(self.fi, self.m, self.vm, land=True)
        bb["fingerprint"] = {"u_hover_measured": fp.u_hover_measured, "stored": fp.u_hover_stored,
                             "mismatch": fp.mismatch, "passed": fp.passed}
        self.gcs.log(self.pilot.state.t, "preflight",
                     f"fingerprint u_hover {fp.u_hover_measured:.3f} vs stored {fp.u_hover_stored:.3f} "
                     f"({fp.mismatch:.1%}) {'ok' if fp.passed else 're-identified'}")
        if not fp.passed and fp.vm is not None:
            self.vm = fp.vm
            self.pilot.set_model(fp.vm)
        self.pilot.state = self.fi.get_state()
        return bt.SUCCESS

    def a_takeoff(self, bb) -> str:
        if bb.get("airborne_once"):
            return bt.SUCCESS
        bb["airborne_once"] = True
        self.t0 = self.pilot.state.t
        self.gcs.log(self.t0, "mission", f"takeoff ({self.cfg.mode} search)")
        self.nav.takeoff(self.cfg.altitude)
        if self.cfg.mode == "indoor":
            self.nav.look_around()
            if self.cfg.entry is not None:
                self.nav.goto(self.cfg.entry)
        return bt.SUCCESS

    def a_operator(self, bb) -> str:
        cmd = bb.pop("op")
        bb["flags"].discard("operator")
        self._clear_interrupt()
        t = self.pilot.state.t
        if cmd.kind == "pause":
            self.gcs.log(t, "operator", "paused: holding position")
            p = self.pilot.state.p.copy()
            while True:
                self.nav.hover(0.5, p)        # the per-cycle monitor hands over the next command
                nxt = bb.get("op")
                if nxt is not None and nxt.kind != "pause":
                    self.gcs.log(self.pilot.state.t, "operator", f"{nxt.kind} received")
                    if nxt.kind == "resume":
                        bb.pop("op")
                        bb["flags"].discard("operator")
                    break                     # any other command is handled on the next tick
                if bb["flags"] & {"battery", "fault"}:
                    break
            self._clear_interrupt()
        elif cmd.kind == "goto" and cmd.target is not None:
            st = self.nav.goto(cmd.target)
            self.gcs.log(self.pilot.state.t, "operator", f"go-to {cmd.target}: {st.result}")
            self.nav.hover(2.0)
        elif cmd.kind == "rtl":
            return self._return_and_land("operator return-to-launch")
        elif cmd.kind == "land":
            self.gcs.log(t, "operator", "landing in place")
            self.pilot.land()
            bb["done"] = True
            bb["outcome"] = "landed by operator"
            return bt.SUCCESS
        return bt.RUNNING

    def a_fault(self, bb) -> str:
        self._clear_interrupt()
        s = self.pilot.state
        self.gcs.log(s.t, "fault", f"holding, then landing; last state ({s.p[0]:.1f}, {s.p[1]:.1f}, {s.p[2]:.1f})")
        for _ in range(int(2.0 / self.fi.companion_dt)):
            self.pilot.cycle(self.pilot.ra.fallback_reference())
            self.nav.perceive()
        self.pilot.land()
        bb["done"] = True
        bb["outcome"] = "landed after fault"
        return bt.SUCCESS

    def a_battery(self, bb) -> str:
        return self._return_and_land("battery return-to-home")

    def a_link(self, bb) -> str:
        self._clear_interrupt()
        home = np.array(self.cfg.home)
        st = self.nav.goto(home)              # returns early ("interrupted") once the link is back
        if st.result == "arrived" and "link" in bb["flags"]:
            # loiter at home (where the link was last good) before giving up
            self.gcs.log(self.pilot.state.t, "monitor", "home reached without datalink: loitering")
            t_end = self.pilot.state.t + self.cfg.link_loss_continue_s
            while self.pilot.state.t < t_end and "link" in bb["flags"] and not (bb["flags"] & {"battery", "fault"}):
                self.nav.hover(0.5)
            if "link" in bb["flags"]:
                return self._return_and_land("datalink not restored")
            self.gcs.log(self.pilot.state.t, "mission", "datalink back: resuming search")
        self._clear_interrupt()
        return bt.RUNNING

    def a_investigate(self, bb) -> str:
        self._clear_interrupt()
        tr = self.tracker.candidates()[0]
        tr.investigated = True
        s = self.pilot.state
        self.gcs.log(s.t, "candidate", f"candidate {tr.id} at ({tr.p[0]:.1f}, {tr.p[1]:.1f}): re-observing")
        if self.cfg.mode == "indoor":
            vp = self._indoor_viewpoint(tr)
            if vp is not None:
                self.nav.goto(vp)
            s = self.pilot.state
            yaw = math.atan2(tr.p[1] - s.p[1], tr.p[0] - s.p[0])
            self._turn_to(yaw)
            self.nav.hover(2.5, yaw=yaw)
        else:
            d = tr.p[:2] - s.p[:2]
            off = np.array([-d[1], d[0]]) / max(np.linalg.norm(d), 1e-6) * 4.0     # a second, offset pass
            target = np.array([tr.p[0] + off[0], tr.p[1] + off[1], self.cfg.altitude])
            self._fly_direct(target)
            self.nav.hover(2.5)
        if not tr.confirmed and tr.hits < 3:
            tr.rejected = True
            self.gcs.log(self.pilot.state.t, "candidate", f"candidate {tr.id} not seen again: rejected")
        return bt.RUNNING

    def _indoor_viewpoint(self, tr) -> np.ndarray | None:
        """A free spot 2-3 m from the candidate, seen from a different side than before."""
        esdf = self.grid.esdf()
        first = tr.viewpoints[0][:2] if tr.viewpoints else self.pilot.state.p[:2]
        best, best_score = None, -1.0
        for ang in np.linspace(0, 2 * math.pi, 16, endpoint=False):
            for r in (2.0, 2.5, 3.0):
                q = tr.p[:2] + r * np.array([math.cos(ang), math.sin(ang)])
                i, j = self.grid.cell(q)
                if not self.grid.inside(i, j) or not self.grid.free[i, j] or esdf[i, j] < self.r_safe + 0.1:
                    continue
                if not self.nav.planner.segment_clear(q, tr.p[:2], 0.05):   # needs a line of sight
                    continue
                score = np.linalg.norm(q - first)
                if score > best_score:
                    best, best_score = q, score
        return best

    def _turn_to(self, yaw: float, rate: float = 1.0) -> None:
        s = self.pilot.state
        y0 = yaw_of(s.R)
        dy = (yaw - y0 + math.pi) % (2 * math.pi) - math.pi
        n = max(1, int(abs(dy) / rate / self.fi.companion_dt))
        p = s.p.copy()
        for k in range(n):
            self.pilot.cycle(Reference(p=p, yaw=y0 + dy * (k + 1) / n))
            self.nav.perceive()

    def _fly_direct(self, target: np.ndarray) -> str:
        s = self.pilot.state
        traj = Trajectory([s.p.copy(), np.asarray(target, float)], self.nav.limits(), yaw0=yaw_of(s.R))
        return self.nav.follow(traj).result

    def a_search(self, bb) -> str:
        self._clear_interrupt()
        if self.cfg.mode == "indoor":
            res = self.nav.explore(time_budget=30.0)
            if res["result"] == "complete":
                bb["search_done"] = True
                self.gcs.log(self.pilot.state.t, "mission", "exploration complete: no frontiers left")
            return bt.RUNNING
        if bb["legs"] is None:
            bb["legs"] = self._coverage_legs()
        if bb["leg_i"] >= len(bb["legs"]):
            bb["search_done"] = True
            self.gcs.log(self.pilot.state.t, "mission", "coverage pattern complete")
            return bt.RUNNING
        a, b = bb["legs"][bb["leg_i"]]
        s = self.pilot.state
        if np.linalg.norm(s.p - a) > 1.0 and self._fly_direct(a) == "interrupted":
            return bt.RUNNING
        if self._fly_direct(b) == "arrived":
            bb["leg_i"] += 1
        return bt.RUNNING

    def _coverage_legs(self) -> list[tuple[np.ndarray, np.ndarray]]:
        x0, y0, x1, y1 = self.cfg.search_bounds
        h = self.cfg.altitude
        s = track_spacing(self.m, h)
        n = max(2, math.ceil((y1 - y0) / s) + 1)
        legs = []
        for i, y in enumerate(np.linspace(y0, y1, n)):
            xa, xb = (x0, x1) if i % 2 == 0 else (x1, x0)
            legs.append((np.array([xa, y, h]), np.array([xb, y, h])))
        return legs

    def a_return(self, bb) -> str:
        return self._return_and_land("search finished")

    def _return_and_land(self, why: str) -> str:
        self._clear_interrupt()
        bb = self.bb
        self.gcs.log(self.pilot.state.t, "mission", f"returning home: {why}")
        home = np.array(self.cfg.home, float)
        arrived = False
        for _ in range(3):
            if self.cfg.mode == "indoor":
                st = self.nav.goto(home)
            else:
                st = self.nav.follow(Trajectory([self.pilot.state.p.copy(), np.r_[home, self.cfg.altitude]],
                                                self.nav.limits(), yaw0=yaw_of(self.pilot.state.R)))
            if st.result == "fault":
                break
            if st.result == "arrived":
                arrived = True
                break
            self.gcs.log(self.pilot.state.t, "mission", f"return leg: {st.result} {st.detail}")
            self._clear_interrupt()
        if not arrived and self.pilot.ra.tripped is None and self.cfg.mode == "indoor":
            arrived = self._retrace_breadcrumbs(home)
        if not arrived and self.pilot.ra.tripped is None:
            self._move_to_landing_spot()
        self.pilot.land()
        p = self.pilot.state.p
        self.gcs.log(self.pilot.state.t, "mission", f"landed at ({p[0]:.1f}, {p[1]:.1f})")
        bb["done"] = True
        bb["outcome"] = why
        return bt.SUCCESS

    def _retrace_breadcrumbs(self, home: np.ndarray) -> bool:
        """No path home on the map: fly back along the trail already flown (it was
        passable), at walking pace, then on to home."""
        trail = [b for b in reversed(self.breadcrumbs)]
        if len(trail) < 2:
            return False
        self.gcs.log(self.pilot.state.t, "mission", f"no planned path home: retracing {len(trail)} breadcrumbs")
        pts = [self.pilot.state.p[:2].copy()] + [b[:2] for b in trail] + [home]
        keep = [pts[0]]                                  # thin the trail where straight lines are clear
        i = 0
        while i < len(pts) - 1:
            j = min(len(pts) - 1, i + 12)
            while j > i + 1 and not self.nav.planner.segment_clear(pts[i], pts[j], self.radius + 0.1):
                j -= 1
            keep.append(pts[j])
            i = j
        alt = self.cfg.altitude
        wps = [np.array([q[0], q[1], alt]) for q in keep]
        lim = Limits(v_h=1.0, a_h=1.0, v_v=0.5, a_v=0.5)
        st = self.nav.follow(Trajectory(wps, lim, yaw_mode="velocity", yaw0=yaw_of(self.pilot.state.R)))
        return st.result == "arrived"

    def _move_to_landing_spot(self) -> None:
        """Never land on furniture: pick the nearest spot clear in both the flight-band and the
        low-obstacle map (within 4 m) and land there."""
        s = self.pilot.state
        clear = np.minimum(self.grid.esdf(), self.low_grid.esdf())
        known = self.grid.free & ~self.low_grid.occupied
        best, bd = None, 4.0
        for i, j in np.argwhere(known & (clear >= self.radius + 0.3)):
            q = self.grid.center(i, j)
            d = float(np.linalg.norm(q - s.p[:2]))
            if d < bd:
                best, bd = q, d
        if best is not None and bd > 0.2:
            self.gcs.log(s.t, "mission", f"moving {bd:.1f} m to a clear landing spot")
            self.nav.goto(best)

    # ------------------------------------------------------------------ tree
    def tree(self) -> bt.Node:
        f = lambda name: (lambda bb: name in bb["flags"])
        return bt.Sequence("mission", [
            bt.Action("preflight fingerprint", self.a_preflight),
            bt.Action("takeoff", self.a_takeoff),
            bt.Selector("main", [
                bt.Sequence("operator", [bt.Condition("operator command?", f("operator")),
                                         bt.Action("handle command", self.a_operator)]),
                bt.Sequence("fault", [bt.Condition("RA/estimator fault?", f("fault")),
                                      bt.Action("hold and land", self.a_fault)]),
                bt.Sequence("battery", [bt.Condition("battery low?", f("battery")),
                                        bt.Action("return and land", self.a_battery)]),
                bt.Sequence("datalink", [bt.Condition("link lost too long?", f("link")),
                                         bt.Action("return to regain link", self.a_link)]),
                bt.Sequence("investigate", [bt.Condition("candidate victim?", lambda bb: bool(self.tracker.candidates())),
                                            bt.Action("re-observe and confirm", self.a_investigate)]),
                bt.Sequence("search", [bt.Condition("search not done?", lambda bb: not bb["search_done"]),
                                       bt.Action("search step", self.a_search)]),
                bt.Action("return home and land", self.a_return),
            ]),
        ])

    def run(self) -> SarResult:
        tree = self.tree()
        status = bt.RUNNING
        for _ in range(2000):
            self.bb["trace"] = []
            status = tree.tick(self.bb)
            if self.bb["done"] or status == bt.FAILURE:
                break
        res = SarResult(outcome=self.bb.get("outcome", status))
        res.confirmed = [{"id": t.id, "p": t.p.tolist(), "confidence": t.confidence, "hits": t.hits,
                          "sources": sorted(t.sources)} for t in self.tracker.confirmed()]
        res.events = list(self.gcs.events)
        res.duration_s = self.pilot.state.t - self.t0
        res.trips = [x.reason for x in self.pilot.ra.history]
        res.fingerprint = self.bb.get("fingerprint")
        res.coverage = self.coverage.fraction()
        return res

    def occupancy_export(self) -> dict:
        g = self.grid
        cells = np.zeros((g.nx, g.ny), np.int8)
        cells[g.free] = 1
        cells[g.occupied] = 2
        return {"x0": g.x0, "y0": g.y0, "res": g.res, "nx": g.nx, "ny": g.ny, "cells": cells.ravel().tolist()}
