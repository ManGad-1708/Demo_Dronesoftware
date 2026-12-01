"""Standard sensor messages and sensor-geometry helpers (autonomy side).

Every sensor plugin publishes one of these types, so downstream modules never
know which camera or LiDAR produced the data (design doc: "Perception").

Sensor frame convention: x along the optical axis / forward, y left, z up (the
same FLU convention as the body). Extrinsics are [x, y, z, roll, pitch, yaw] of
the sensor in the body frame, as written in the Drone Descriptor.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .control import rot_from_rpy


@dataclass
class RangeImage:
    """Depth camera or LiDAR returns. ``ranges[i]`` is along ``dirs[i]``; NaN = no return."""
    t: float
    sensor_type: str          # "depth_camera" | "lidar_3d"
    dirs: np.ndarray          # (N, 3) unit rays in the sensor frame
    ranges: np.ndarray        # (N,)
    max_range: float
    shape: tuple[int, int] | None = None   # (rows, cols) when the rays form an image

    def points(self) -> np.ndarray:
        ok = np.isfinite(self.ranges)
        return self.dirs[ok] * self.ranges[ok, None]


@dataclass
class ThermalImage:
    t: float
    temps: np.ndarray         # (rows, cols) apparent temperature, deg C
    hfov_deg: float
    vfov_deg: float


@dataclass
class Detection:
    """A person detection in image coordinates, from any detector (RGB or thermal)."""
    t: float
    camera: str
    bbox: tuple[float, float, float, float]   # (col_min, row_min, col_max, row_max), pixels
    confidence: float
    image_shape: tuple[int, int]              # (rows, cols)
    hfov_deg: float
    vfov_deg: float
    source: str = "rgb"                       # "rgb" | "thermal"


# --------------------------------------------------------------------------- geometry
def camera_rays(cols: int, rows: int, hfov_deg: float, vfov_deg: float) -> np.ndarray:
    """Unit rays of a pinhole camera, row-major from the top-left pixel (sensor FLU frame)."""
    fx = (cols / 2) / math.tan(math.radians(hfov_deg) / 2)
    fy = (rows / 2) / math.tan(math.radians(vfov_deg) / 2)
    u = np.arange(cols) + 0.5 - cols / 2
    v = np.arange(rows) + 0.5 - rows / 2
    uu, vv = np.meshgrid(u, v)
    d = np.stack([np.ones_like(uu), -uu / fx, -vv / fy], axis=-1).reshape(-1, 3)
    return d / np.linalg.norm(d, axis=1, keepdims=True)


def pixel_ray(col: float, row: float, cols: int, rows: int, hfov_deg: float, vfov_deg: float) -> np.ndarray:
    fx = (cols / 2) / math.tan(math.radians(hfov_deg) / 2)
    fy = (rows / 2) / math.tan(math.radians(vfov_deg) / 2)
    d = np.array([1.0, -(col - cols / 2) / fx, -(row - rows / 2) / fy])
    return d / np.linalg.norm(d)


def lidar_rays(n_az: int, elevations_deg) -> np.ndarray:
    az = np.linspace(-math.pi, math.pi, n_az, endpoint=False)
    el = np.radians(np.asarray(elevations_deg, float))
    A, E = np.meshgrid(az, el)
    d = np.stack([np.cos(E) * np.cos(A), np.cos(E) * np.sin(A), np.sin(E)], axis=-1).reshape(-1, 3)
    return d


@dataclass
class Extrinsics:
    pos: np.ndarray           # sensor origin in body frame, m
    R: np.ndarray             # sensor -> body rotation

    @classmethod
    def from_list(cls, e) -> Extrinsics:
        e = list(e) if e is not None else [0, 0, 0, 0, 0, 0]
        return cls(np.array(e[:3], float), rot_from_rpy(*e[3:6]))

    def to_world(self, p_body_w: np.ndarray, R_body_w: np.ndarray):
        """World pose of the sensor given the body pose."""
        return p_body_w + R_body_w @ self.pos, R_body_w @ self.R


def extrinsics_for(manifest, sensor_type: str) -> Extrinsics:
    for s in manifest.sensors:
        if s["type"] == sensor_type and s.get("extrinsics") is not None:
            return Extrinsics.from_list(s["extrinsics"])
    return Extrinsics.from_list(None)


def to_world_points(frame: RangeImage, ext: Extrinsics, p_body: np.ndarray, R_body: np.ndarray) -> np.ndarray:
    o, R = ext.to_world(p_body, R_body)
    return o + frame.points() @ R.T
