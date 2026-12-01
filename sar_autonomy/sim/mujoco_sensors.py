"""Ray-cast sensor models against the MuJoCo world (simulation side).

They stand in for the Gazebo sensor plugins of the build plan (task 3.1):
depth camera, 3-D LiDAR, thermal camera, an RGB person-detector emulator,
GNSS and a drifting odometry source. Each model knows the *true* mount and
world, adds noise, dropouts, latency and a fog/visibility effect, and
produces only what the real device would output: ranges, pixels or
detections. No ground truth leaks into the messages.

Batched ray casting uses ``mujoco.mj_multiRay`` (no OpenGL needed).
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

import mujoco
import numpy as np

from ..control import rot_from_rpy
from ..sensors import Detection, RangeImage, ThermalImage, camera_rays, lidar_rays
from .mujoco_sim import MujocoMultirotorSim


@dataclass
class Mount:
    pos: np.ndarray
    R: np.ndarray

    @classmethod
    def from_list(cls, e) -> Mount:
        return cls(np.array(e[:3], float), rot_from_rpy(*e[3:6]))


class _RayCaster:
    def __init__(self, sim: MujocoMultirotorSim, dirs_sensor: np.ndarray, mount: Mount, max_range: float):
        self.sim, self.dirs, self.mount, self.max_range = sim, dirs_sensor, mount, max_range
        n = len(dirs_sensor)
        self._geom = np.zeros(n, np.int32)
        self._dist = np.zeros(n)

    def cast(self) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        s = self.sim
        R = s.R
        origin = s.data.xpos[s.body_id] + R @ self.mount.pos
        Rs = R @ self.mount.R
        vec = self.dirs @ Rs.T
        mujoco.mj_multiRay(s.model, s.data, origin, np.ascontiguousarray(vec).ravel(), None, 1, s.body_id,
                           self._geom, self._dist, None, len(self.dirs), self.max_range)
        dist = self._dist.copy()
        dist[(self._geom < 0) | (dist < 0) | (dist > self.max_range)] = np.nan
        return dist, self._geom.copy(), origin, vec


class _Delayed:
    """Publishes frames at a fixed rate, each available ``latency`` after capture."""

    def __init__(self, rate_hz: float, latency: float):
        self.period, self.latency = 1.0 / rate_hz, latency
        self._next = 0.0
        self._queue: deque = deque()

    def tick(self, t: float, capture) -> list:
        if t + 1e-9 >= self._next:
            self._next = t + self.period
            self._queue.append((t + self.latency, capture()))
        out = []
        while self._queue and self._queue[0][0] <= t + 1e-9:
            out.append(self._queue.popleft()[1])
        return out


# --------------------------------------------------------------------------- range sensors
class DepthCameraSim:
    """Stereo depth camera: noise grows with range squared, returns fade with fog."""

    def __init__(self, sim, mount: Mount, cols=48, rows=32, hfov=87.0, vfov=58.0, max_range=10.0,
                 rate=15.0, latency=0.05, sigma_k=0.002, visibility=math.inf, seed=0):
        self.dirs = camera_rays(cols, rows, hfov, vfov)
        self.rc = _RayCaster(sim, self.dirs, mount, max_range)
        self.shape, self.max_range, self.sigma_k = (rows, cols), max_range, sigma_k
        self.visibility = visibility
        self.rng = np.random.default_rng(seed)
        self.pub = _Delayed(rate, latency)
        self.sim = sim

    def _capture(self) -> RangeImage:
        r, _, _, _ = self.rc.cast()
        ok = np.isfinite(r)
        r[ok] += self.sigma_k * r[ok] ** 2 * self.rng.standard_normal(ok.sum())
        p_valid = np.exp(-2.0 * np.nan_to_num(r, nan=0.0) / self.visibility) * 0.98   # two-way fog + 2 % dropout
        r[self.rng.random(len(r)) > p_valid] = np.nan
        return RangeImage(self.sim.t, "depth_camera", self.dirs, r, self.max_range, self.shape)

    def poll(self) -> list[RangeImage]:
        return self.pub.tick(self.sim.t, self._capture)


class LidarSim:
    """Livox-Mid-360-like 3-D LiDAR (360 deg x -7..52 deg), reduced ray count."""

    def __init__(self, sim, mount: Mount, n_az=120, elevations=(-7, 0, 7, 15, 24, 33, 42, 52), max_range=40.0,
                 rate=10.0, latency=0.1, sigma=0.02, visibility=math.inf, seed=0):
        self.dirs = lidar_rays(n_az, elevations)
        self.rc = _RayCaster(sim, self.dirs, mount, max_range)
        self.shape = (len(elevations), n_az)
        self.max_range, self.sigma, self.visibility = max_range, sigma, visibility
        self.rng = np.random.default_rng(seed)
        self.pub = _Delayed(rate, latency)
        self.sim = sim

    def _capture(self) -> RangeImage:
        r, _, _, _ = self.rc.cast()
        ok = np.isfinite(r)
        r[ok] += self.sigma * self.rng.standard_normal(ok.sum())
        p_valid = np.exp(-2.0 * np.nan_to_num(r, nan=0.0) / self.visibility) * 0.99
        r[self.rng.random(len(r)) > p_valid] = np.nan
        return RangeImage(self.sim.t, "lidar_3d", self.dirs, r, self.max_range, self.shape)

    def poll(self) -> list[RangeImage]:
        return self.pub.tick(self.sim.t, self._capture)


# --------------------------------------------------------------------------- cameras
class _GeomTemps:
    """Per-geom surface temperature (people warm, set distractors hot, the rest ambient)."""

    def __init__(self, sim: MujocoMultirotorSim, seed=0):
        m, w = sim.model, sim.world
        self.temps = np.full(m.ngeom, w.ambient_temp_c)
        self.person_geoms: dict[int, int] = {}                 # geom id -> person index
        names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "" for g in range(m.ngeom)]
        for g, nm in enumerate(names):
            if nm == "ground":
                self.temps[g] = w.ground_temp_c
        for i, b in enumerate(w.boxes):
            nm = b.name or f"box{i}"
            if b.temp_c is not None and nm in names:
                self.temps[names.index(nm)] = b.temp_c
        for i, p in enumerate(w.people):
            nm = p.name or f"person{i}"
            for part, dt in (("_torso", 0.0), ("_head", 1.5)):
                if nm + part in names:
                    g = names.index(nm + part)
                    self.temps[g] = p.temp_c + dt
                    self.person_geoms[g] = i
        self.ambient = w.ambient_temp_c


class ThermalCameraSim:
    """Uncooled LWIR camera (FLIR-Boson-like) at reduced resolution."""

    def __init__(self, sim, mount: Mount, cols=80, rows=64, hfov=50.0, vfov=40.0, max_range=150.0,
                 rate=9.0, latency=0.06, noise=0.15, seed=0):
        self.dirs = camera_rays(cols, rows, hfov, vfov)
        self.rc = _RayCaster(sim, self.dirs, mount, max_range)
        self.temps = _GeomTemps(sim, seed)
        self.shape, self.hfov, self.vfov, self.noise = (rows, cols), hfov, vfov, noise
        self.rng = np.random.default_rng(seed)
        self.pub = _Delayed(rate, latency)
        self.sim = sim
        # fixed-pattern ground texture so the background is not uniform
        self._texture = self.rng.normal(0.0, 0.6, 4096)

    def _capture(self) -> ThermalImage:
        r, g, origin, vec = self.rc.cast()
        T = np.full(len(r), -20.0)                              # sky
        hit = np.isfinite(r)
        T[hit] = self.temps.temps[g[hit]]
        ground = hit & (g == self.sim.ground_geom)
        if ground.any():                                       # texture tied to the ground position
            pts = origin + vec[ground] * r[ground, None]
            idx = ((np.floor(pts[:, 0] / 2.0) * 73 + np.floor(pts[:, 1] / 2.0) * 151).astype(np.int64)) % 4096
            T[ground] += self._texture[idx]
        att = np.exp(-np.nan_to_num(r, nan=0.0) / 400.0)       # atmospheric attenuation
        T[hit] = self.temps.ambient + (T[hit] - self.temps.ambient) * att[hit]
        T += self.noise * self.rng.standard_normal(len(T))
        return ThermalImage(self.sim.t, T.reshape(self.shape), self.hfov, self.vfov)

    def poll(self) -> list[ThermalImage]:
        return self.pub.tick(self.sim.t, self._capture)


class RgbDetectorEmulator:
    """Stands in for a trained RGB person detector (BUILD_PLAN 4.1 needs a GPU to train one).

    It ray-casts the camera image, finds pixels that see a person, and reports a
    bounding box with a detector-like error model: recall falls off with the
    person's apparent size, boxes jitter, and false positives appear at a set rate.
    Clearly a simulation stand-in: swap in an ONNX/TensorRT model on real hardware.
    """

    def __init__(self, sim, mount: Mount, cols=96, rows=64, hfov=78.0, vfov=52.0, max_range=40.0,
                 rate=5.0, latency=0.1, min_pixels=4, fp_rate=0.02, seed=0):
        self.dirs = camera_rays(cols, rows, hfov, vfov)
        self.rc = _RayCaster(sim, self.dirs, mount, max_range)
        self.temps = _GeomTemps(sim, seed)
        self.shape, self.hfov, self.vfov = (rows, cols), hfov, vfov
        self.min_pixels, self.fp_rate = min_pixels, fp_rate
        self._person_lut = np.full(sim.model.ngeom, -1)
        for gid, person in self.temps.person_geoms.items():
            self._person_lut[gid] = person
        self.rng = np.random.default_rng(seed)
        self.pub = _Delayed(rate, latency)
        self.sim = sim

    def _capture(self) -> list[Detection]:
        r, g, _, _ = self.rc.cast()
        rows, cols = self.shape
        out = []
        who = np.where(np.isfinite(r) & (g >= 0), self._person_lut[np.clip(g, 0, None)], -1)
        for person in set(who[who >= 0].tolist()):
            idx = np.flatnonzero(who == person)
            n = len(idx)
            recall = 0.95 * (1.0 - math.exp(-n / (2.0 * self.min_pixels)))
            if self.rng.random() > recall:
                continue
            rr, cc = np.divmod(idx, cols)
            j = self.rng.normal(0, 0.6, 4)
            bbox = (cc.min() + j[0], rr.min() + j[1], cc.max() + 1 + j[2], rr.max() + 1 + j[3])
            conf = float(np.clip(0.55 + 0.4 * (1 - math.exp(-n / 10.0)) + self.rng.normal(0, 0.05), 0.3, 0.99))
            out.append(Detection(self.sim.t, "rgb", bbox, conf, self.shape, self.hfov, self.vfov, "rgb"))
        if self.rng.random() < self.fp_rate:
            c, rw = self.rng.uniform(0, cols - 4), self.rng.uniform(0, rows - 4)
            out.append(Detection(self.sim.t, "rgb", (c, rw, c + 3, rw + 3), float(self.rng.uniform(0.3, 0.6)),
                                 self.shape, self.hfov, self.vfov, "rgb"))
        return out

    def poll(self) -> list[list[Detection]]:
        return self.pub.tick(self.sim.t, self._capture)


# --------------------------------------------------------------------------- navigation sensors
@dataclass
class GnssFix:
    t: float
    p: np.ndarray             # ENU position, m (local tangent plane)
    sats: int
    hdop: float
    valid: bool


@dataclass
class OdometrySample:
    t: float
    p: np.ndarray             # odometry-frame position (drifts), m
    v: np.ndarray
    R: np.ndarray


class GnssSim:
    """GNSS fix: good in the open, lost under roofs (the world's ``indoor_regions``)."""

    def __init__(self, sim, indoor_regions: list[tuple[float, float, float, float]] | None = None,
                 sigma=0.5, rate=5.0, seed=0):
        self.sim, self.sigma = sim, sigma
        self.regions = indoor_regions or []
        self.rng = np.random.default_rng(seed)
        self.pub = _Delayed(rate, 0.1)
        self._bias = np.zeros(3)

    def indoors(self, p) -> bool:
        return any(x0 <= p[0] <= x1 and y0 <= p[1] <= y1 for x0, y0, x1, y1 in self.regions)

    def _capture(self) -> GnssFix:
        p = self.sim.p
        if self.indoors(p):
            return GnssFix(self.sim.t, np.full(3, np.nan), 2, 25.0, False)
        self._bias += 0.02 * (-self._bias) + 0.03 * self.rng.standard_normal(3)
        return GnssFix(self.sim.t, p + self._bias + self.sigma * self.rng.standard_normal(3), 14, 0.8, True)

    def poll(self) -> list[GnssFix]:
        return self.pub.tick(self.sim.t, self._capture)


class OdometrySim:
    """VIO/LIO-like odometry: smooth, accurate locally, drifting ~``drift`` of distance flown."""

    def __init__(self, sim, drift=0.01, rate=30.0, seed=0):
        self.sim, self.drift = sim, drift
        self.rng = np.random.default_rng(seed)
        self.pub = _Delayed(rate, 0.02)
        self._p_prev = sim.p.copy()
        self._err = np.zeros(3)
        self._dir = self.rng.normal(size=3)
        self._dir /= np.linalg.norm(self._dir)

    def _capture(self) -> OdometrySample:
        p = self.sim.p
        step = float(np.linalg.norm(p - self._p_prev))
        self._p_prev = p.copy()
        self._dir += 0.05 * self.rng.normal(size=3)
        self._dir /= np.linalg.norm(self._dir)
        self._err += self.drift * step * self._dir
        return OdometrySample(self.sim.t, p + self._err, self.sim.v.copy(), self.sim.R)

    def poll(self) -> list[OdometrySample]:
        return self.pub.tick(self.sim.t, self._capture)


@dataclass
class SensorRig:
    """All simulated sensors on one drone, polled once per autonomy cycle."""
    depth: DepthCameraSim | None = None
    lidar: LidarSim | None = None
    thermal: ThermalCameraSim | None = None
    rgb: RgbDetectorEmulator | None = None
    gnss: GnssSim | None = None
    odom: OdometrySim | None = None
    extras: dict = field(default_factory=dict)

    def poll(self) -> dict[str, list]:
        out = {}
        for name in ("depth", "lidar", "thermal", "rgb", "gnss", "odom"):
            dev = getattr(self, name)
            if dev is not None:
                frames = dev.poll()
                if frames:
                    out[name] = frames
        return out
