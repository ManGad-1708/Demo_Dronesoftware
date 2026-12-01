"""Mission runner and mission generators (BUILD_PLAN task 1.7).

The runner flies a list of waypoints at 100 Hz through the shared Pilot loop
(state -> reference -> controller -> runtime assurance -> CTBR) with every
limit taken from the Vehicle Model, the governor and the Capability Manifest.

Generators:
  * common_rectangle      - the course both drones fly (20 x 8 m, 2 laps)
  * corridor_sweep        - indoor serpentine through corridors (half-width 1.0 m)
  * lawnmower             - outdoor coverage; track spacing from the camera FOV

Frames: world ENU. SI units.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .discovery import CapabilityManifest
from .flight_interface import FlightInterface
from .governor import SpeedLimit, speed_limit
from .onboarding import planning_accel
from .pilot import FlightLog, Pilot
from .trajectory import Limits, Trajectory
from .vehicle_model import VehicleModel

CORRIDOR_HALF_WIDTH = 1.0
CRUISE_FRACTION = 0.95   # plan cruise just below v_max: tracking margin so the achieved peak stays <= v_max


# --------------------------------------------------------------------------- generators
def common_rectangle(origin=(0.0, 0.0), alt: float = 2.0, size=(20.0, 8.0), laps: int = 2) -> list[np.ndarray]:
    x0, y0 = origin
    w, h = size
    corners = [(x0, y0), (x0 + w, y0), (x0 + w, y0 + h), (x0, y0 + h)]
    wps = [np.array([x0, y0, 0.0]), np.array([x0, y0, alt])]
    for _ in range(laps):
        for c in corners[1:] + corners[:1]:
            wps.append(np.array([c[0], c[1], alt]))
    wps.append(np.array([x0, y0, 0.0]))
    return wps


@dataclass
class Corridors:
    """Corridor centrelines (2-D polyline segments) of an indoor floor."""
    segments: list[tuple[np.ndarray, np.ndarray]]
    half_width: float = CORRIDOR_HALF_WIDTH

    def distance(self, xy: np.ndarray) -> float:
        """Distance from a point to the nearest corridor centreline."""
        best = math.inf
        for a, b in self.segments:
            ab = b - a
            t = float(np.clip(np.dot(xy - a, ab) / max(np.dot(ab, ab), 1e-12), 0.0, 1.0))
            best = min(best, float(np.linalg.norm(xy - (a + t * ab))))
        return best


def corridor_sweep(origin=(0.0, 0.0), alt: float = 1.2, length: float = 25.0, n_corridors: int = 4,
                   spacing: float = 5.0) -> tuple[list[np.ndarray], Corridors]:
    """Serpentine through parallel corridors joined at alternate ends (a typical floor)."""
    x0, y0 = origin
    pts2d = []
    for i in range(n_corridors):
        y = y0 + i * spacing
        xs = (x0, x0 + length) if i % 2 == 0 else (x0 + length, x0)
        pts2d += [np.array([xs[0], y]), np.array([xs[1], y])]
    segs = [(pts2d[i], pts2d[i + 1]) for i in range(len(pts2d) - 1)]
    wps = [np.array([x0, y0, 0.0])] + [np.array([p[0], p[1], alt]) for p in pts2d]
    # return along the corridors, then land at the start
    wps += [np.array([p[0], p[1], alt]) for p in reversed(pts2d[:-1])] + [np.array([x0, y0, 0.0])]
    return wps, Corridors(segs)


def track_spacing(manifest: CapabilityManifest, altitude: float, overlap: float = 0.8) -> float:
    """0.8 * swath width of the detection camera (thermal preferred) at this altitude."""
    cams = manifest.detection_cameras
    cam = next((c for c in cams if c["type"] == "thermal"), cams[0] if cams else None)
    if cam is None or not cam.get("hfov_deg"):
        raise ValueError("no detection camera with a known field of view")
    return overlap * 2.0 * altitude * math.tan(math.radians(cam["hfov_deg"]) / 2.0)


def lawnmower(manifest: CapabilityManifest, origin=(0.0, 0.0), size=(120.0, 60.0), alt: float = 30.0) -> list[np.ndarray]:
    x0, y0 = origin
    w, h = size
    s = track_spacing(manifest, alt)
    n = max(2, math.ceil(h / s) + 1)
    ys = np.linspace(y0, y0 + h, n)
    wps = [np.array([x0, y0, 0.0]), np.array([x0, y0, alt])]
    for i, y in enumerate(ys):
        xs = (x0, x0 + w) if i % 2 == 0 else (x0 + w, x0)
        wps += [np.array([xs[0], y, alt]), np.array([xs[1], y, alt])]
    wps += [np.array([x0, y0, alt]), np.array([x0, y0, 0.0])]
    return _dedupe(wps)


def _dedupe(wps: list[np.ndarray]) -> list[np.ndarray]:
    out = [wps[0]]
    for w in wps[1:]:
        if np.linalg.norm(w - out[-1]) > 1e-6:
            out.append(w)
    return out


# --------------------------------------------------------------------------- runner
@dataclass
class MissionResult:
    name: str
    log: FlightLog
    limit: SpeedLimit
    trips: list = field(default_factory=list)
    max_track_err: float = 0.0
    rms_track_err: float = 0.0
    peak_speed: float = 0.0
    corridor_max_dev: float | None = None
    duration_s: float = 0.0
    completed: bool = False

    @property
    def v_max(self) -> float:
        return self.limit.v_max


def yaw_mode_for(manifest: CapabilityManifest) -> str:
    """Point the nose along the path when the obstacle sensor only looks forward."""
    fwd = [s for s in manifest.sensors if s.get("obstacle_range_m")]
    if fwd and max(s.get("hfov_deg") or 0.0 for s in fwd) < 180.0:
        return "velocity"
    return "fixed"


class MissionRunner:
    def __init__(self, fi: FlightInterface, vm: VehicleModel, manifest: CapabilityManifest,
                 high_speed_allowed: bool, use_l1: bool = True, on_cycle=None):
        self.fi, self.vm, self.manifest = fi, vm, manifest
        self.limit = speed_limit(vm, high_speed_allowed)
        self.pilot = Pilot(fi, vm, use_l1=use_l1, v_max=self.limit.v_max, on_cycle=on_cycle)
        self.pilot.limit_speed = True
        self.yaw_mode = yaw_mode_for(manifest)

    def limits(self) -> Limits:
        vm = self.vm
        return Limits(v_h=CRUISE_FRACTION * self.limit.v_max, a_h=planning_accel(vm),
                      v_v=min(2.0, self.limit.v_max), a_v=min(1.5, 0.5 * vm.a_max_up))

    def run(self, name: str, waypoints: list[np.ndarray], corridors: Corridors | None = None) -> MissionResult:
        pl = self.pilot
        self.fi.arm()
        pl.z_ground = float(pl.state.p[2])
        traj = Trajectory(waypoints, self.limits(), yaw_mode=self.yaw_mode, yaw0=0.0)
        pl.tag = name
        n0 = len(pl.log)
        t0 = pl.state.t
        # the final waypoint is on the ground: fly to just above it, then land
        last = waypoints[-1]
        if last[2] <= pl.z_ground + 0.05:
            traj = Trajectory(waypoints[:-1] + [last + np.array([0.0, 0.0, 0.5])], self.limits(),
                              yaw_mode=self.yaw_mode, yaw0=0.0)
        pl.fly(traj, settle=1.0)
        res = self._summarise(name, n0, corridors)
        res.completed = pl.ra.tripped is None
        pl.land()
        res.duration_s = pl.state.t - t0
        return res

    def _summarise(self, name: str, n0: int, corridors: Corridors | None) -> MissionResult:
        L = self.pilot.log
        nominal = ~np.array(L.fallback[n0:], bool)    # stats cover nominal flight only
        p, pr, v = (np.array(x[n0:])[nominal] for x in (L.p, L.p_ref, L.v))
        err = np.linalg.norm(p - pr, axis=1)
        res = MissionResult(name=name, log=L, limit=self.limit, trips=list(self.pilot.ra.history),
                            max_track_err=float(err.max()), rms_track_err=float(np.sqrt(np.mean(err ** 2))),
                            peak_speed=float(np.linalg.norm(v[:, :2], axis=1).max()))
        if corridors is not None:
            airborne = p[:, 2] > 0.5
            res.corridor_max_dev = float(max(corridors.distance(q[:2]) for q in p[airborne]))
        return res
