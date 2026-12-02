"""Victim detection, geolocation, tracking and confirmation (BUILD_PLAN 4.1, 4.2).

* ``ThermalPersonDetector``: classical detector on LWIR pixels. A person is a
  connected blob in the human surface-temperature band whose area matches a
  person's projected size at the current range; hotter, bigger blobs (engines,
  sun-heated rocks) are rejected. (The plan's YOLO RGB/thermal detector needs a
  GPU and a labelled dataset to train; this runs anywhere and is the thermal
  head's baseline.)
* RGB detections arrive as ``Detection`` messages from whatever detector the
  camera plugin runs (in simulation: an emulator with a realistic error model).
* ``geolocate``: pixel ray from the estimated camera pose, intersected with the
  ground/floor plane.
* ``VictimTracker``: associates geolocated detections, and confirms a victim only
  after several hits seen from viewpoints at least ``min_baseline`` apart (or by
  both sensors), which suppresses one-frame false positives.

World ENU, metres; temperatures in deg C.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
from scipy import ndimage

from .sensors import Detection, Extrinsics, RangeImage, ThermalImage, pixel_ray

PERSON_AREA_M2 = 1.7 * 0.35          # lying adult seen from above
HUMAN_BAND_C = (26.0, 37.5)


class ThermalPersonDetector:
    def __init__(self, band=HUMAN_BAND_C, min_contrast: float = 6.0):
        self.band, self.min_contrast = band, min_contrast

    def detect(self, img: ThermalImage, range_m: float) -> list[Detection]:
        T = img.temps
        rows, cols = T.shape
        bg = float(np.median(T))
        lo = max(self.band[0], bg + self.min_contrast)
        mask = (T >= lo) & (T <= self.band[1])
        lab, n = ndimage.label(mask, structure=np.ones((3, 3)))
        if n == 0:
            return []
        px_m = 2.0 * range_m * math.tan(math.radians(img.hfov_deg) / 2) / cols     # metres per pixel
        expected = PERSON_AREA_M2 / px_m ** 2
        hot = T > self.band[1]
        out = []
        for k, sl in enumerate(ndimage.find_objects(lab), start=1):
            blob = lab[sl] == k
            area = int(blob.sum())
            # a blob touching much hotter pixels is part of something hotter than a person
            ring = ndimage.binary_dilation(lab == k, iterations=1) & hot
            if ring.sum() > 0.3 * area:
                continue
            ratio = area / max(expected, 1.0)
            if not (0.25 <= ratio <= 3.0) and not (expected < 4 and 1 <= area <= 8):
                continue
            temp = float(T[sl][blob].mean())
            size_score = math.exp(-abs(math.log(max(ratio, 1e-3))))
            temp_score = 1.0 - abs(temp - 32.0) / 8.0
            conf = float(np.clip(0.35 + 0.35 * size_score + 0.3 * temp_score, 0.0, 0.99))
            r0, r1, c0, c1 = sl[0].start, sl[0].stop, sl[1].start, sl[1].stop
            out.append(Detection(img.t, "thermal", (c0, r0, c1, r1), conf, (rows, cols),
                                 img.hfov_deg, img.vfov_deg, "thermal"))
        return out


def geolocate(det: Detection, ext: Extrinsics, p_body: np.ndarray, R_body: np.ndarray,
              ground_z: float = 0.0, target_h: float = 0.15) -> np.ndarray | None:
    c0, r0, c1, r1 = det.bbox
    rows, cols = det.image_shape
    d = pixel_ray((c0 + c1) / 2, (r0 + r1) / 2, cols, rows, det.hfov_deg, det.vfov_deg)
    origin, Rw = ext.to_world(p_body, R_body)
    dw = Rw @ d
    z = ground_z + target_h
    if dw[2] > -1e-3 or origin[2] <= z:
        return None
    s = (z - origin[2]) / dw[2]
    if s > 200.0:
        return None
    return origin + s * dw


def geolocate_depth(det: Detection, depth: RangeImage, det_ext: Extrinsics, depth_ext: Extrinsics,
                    p_body: np.ndarray, R_body: np.ndarray, cone_deg: float = 2.5) -> np.ndarray | None:
    """Range along the detection's ray from an (aligned) depth image: much less sensitive
    than a ground-plane fix when the camera looks at a shallow angle."""
    c0, r0, c1, r1 = det.bbox
    rows, cols = det.image_shape
    d = pixel_ray((c0 + c1) / 2, (r0 + r1) / 2, cols, rows, det.hfov_deg, det.vfov_deg)
    _o_det, R_det = det_ext.to_world(p_body, R_body)
    ray = R_det @ d
    o_dep, R_dep = depth_ext.to_world(p_body, R_body)
    dirs = depth.dirs @ R_dep.T
    near = dirs @ ray > math.cos(math.radians(cone_deg))
    r = depth.ranges[near]
    r = r[np.isfinite(r)]
    if len(r) < 2:
        return None
    pts = o_dep + dirs[near][np.isfinite(depth.ranges[near])] * r[:, None]
    # the person is the nearest consistent surface along the ray (walls are behind)
    k = np.argsort(r)[: max(2, len(r) // 2)]
    return np.median(pts[k], axis=0)


@dataclass
class Track:
    id: int
    p: np.ndarray
    hits: int = 0
    conf_sum: float = 0.0
    viewpoints: list[np.ndarray] = field(default_factory=list)
    sources: set[str] = field(default_factory=set)
    first_t: float = 0.0
    last_t: float = 0.0
    confirmed: bool = False
    reported: bool = False
    investigated: bool = False
    rejected: bool = False
    crop: np.ndarray | None = None
    w_sum: float = 1.0

    @property
    def confidence(self) -> float:
        return self.conf_sum / max(self.hits, 1)

    def baseline(self) -> float:
        if len(self.viewpoints) < 2:
            return 0.0
        v = np.array(self.viewpoints)
        return float(np.max(np.linalg.norm(v - v[0], axis=1)))


class VictimTracker:
    def __init__(self, gate: float = 2.5, min_hits: int = 4, min_conf: float = 0.5, min_baseline: float = 2.0):
        self.gate, self.min_hits, self.min_conf, self.min_baseline = gate, min_hits, min_conf, min_baseline
        self.tracks: list[Track] = []
        self._next = 0

    def add(self, p: np.ndarray, conf: float, viewpoint: np.ndarray, source: str, t: float,
            crop: np.ndarray | None = None, weight: float = 1.0) -> Track:
        """``weight``: confidence in this geolocation (e.g. 1/range^2: near views are
        far more accurate than shallow-angle far ones)."""
        best, bd = None, self.gate
        for tr in self.tracks:
            if tr.rejected:
                continue
            d = float(np.linalg.norm(tr.p[:2] - p[:2]))
            if d < bd:
                best, bd = tr, d
        if best is None:
            best = Track(self._next, p.copy(), first_t=t)
            best.w_sum = weight
            self._next += 1
            self.tracks.append(best)
        else:
            best.w_sum += weight
            f = weight / best.w_sum
            best.p = (1 - f) * best.p + f * p           # weighted mean of the geolocations
        best.hits += 1
        best.conf_sum += conf
        best.last_t = t
        best.sources.add(source)
        if not best.viewpoints or min(np.linalg.norm(np.array(best.viewpoints) - viewpoint, axis=1)) > 0.5:
            best.viewpoints.append(viewpoint.copy())
        if crop is not None and (best.crop is None or conf >= best.confidence):
            best.crop = crop
        self._update(best)
        return best

    def _update(self, tr: Track) -> None:
        if tr.confirmed or tr.rejected:
            return
        multi_view = tr.baseline() >= self.min_baseline or len(tr.sources) >= 2
        if tr.hits >= self.min_hits and tr.confidence >= self.min_conf and multi_view:
            # the same person already confirmed nearby: fold this track into it
            for other in self.tracks:
                if other is not tr and other.confirmed and np.linalg.norm(other.p[:2] - tr.p[:2]) < self.gate:
                    other.hits += tr.hits
                    other.conf_sum += tr.conf_sum
                    tr.rejected = True
                    return
            tr.confirmed = True

    def candidates(self, min_hits: int = 2) -> list[Track]:
        """Unconfirmed tracks worth a detour: seen at least twice at the same place
        (a one-frame false positive never repeats there)."""
        return [t for t in self.tracks
                if not t.confirmed and not t.rejected and not t.investigated and t.hits >= min_hits]

    def confirmed(self) -> list[Track]:
        return [t for t in self.tracks if t.confirmed]
