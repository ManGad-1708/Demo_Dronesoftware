"""Hardware discovery -> Capability Manifest.

Probes the flight controller (version + parameter dump) and the companion
computer's buses, matches devices against a driver registry, merges an
optional human-written Drone Descriptor, and decides which mission modes the
hardware can support (the degradation table in the design doc).
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field
from pathlib import Path

import yaml

from .flight_interface import FlightInterface

# device id -> sensor plugin description.  Ranges are *effective* ranges for
# obstacle sensing (what the speed governor may rely on), not datasheet maxima.
DRIVER_REGISTRY: dict[str, dict] = {
    "8086:0b07": {"type": "depth_camera", "driver": "realsense_d4xx", "obstacle_range_m": 5.0,
                  "latency_s": 0.05, "hfov_deg": 87.0, "also": ["rgb_camera"]},
    "8086:0b3a": {"type": "depth_camera", "driver": "realsense_d4xx", "obstacle_range_m": 5.0,
                  "latency_s": 0.05, "hfov_deg": 87.0, "also": ["rgb_camera"]},
    "03e7:2485": {"type": "depth_camera", "driver": "oak_d", "obstacle_range_m": 6.0,
                  "latency_s": 0.06, "hfov_deg": 72.0, "also": ["rgb_camera"]},
    "2b03:f880": {"type": "depth_camera", "driver": "zed", "obstacle_range_m": 8.0,
                  "latency_s": 0.06, "hfov_deg": 110.0, "also": ["rgb_camera"]},
    "livox:mid360": {"type": "lidar_3d", "driver": "livox_mid360", "obstacle_range_m": 20.0,
                     "latency_s": 0.10, "hfov_deg": 360.0},
    "ouster:os0": {"type": "lidar_3d", "driver": "ouster", "obstacle_range_m": 25.0,
                   "latency_s": 0.10, "hfov_deg": 360.0},
    "09cb:4007": {"type": "thermal", "driver": "flir_boson", "hfov_deg": 50.0},
    "1e4e:0100": {"type": "thermal", "driver": "flir_lepton_purethermal", "hfov_deg": 57.0},
    "046d:0892": {"type": "rgb_camera", "driver": "uvc_camera", "hfov_deg": 78.0},
    "gnss:ublox-m9n": {"type": "gnss", "driver": "fc_gnss"},
    "gnss:ublox-f9p": {"type": "gnss", "driver": "fc_gnss_rtk"},
    "flow:pmw3901": {"type": "optical_flow", "driver": "fc_flow"},
}

ESTIMATOR_PRIORITY = [
    ("lidar_3d", "lidar_inertial_odometry"),
    ("depth_camera", "visual_inertial_odometry"),
    ("gnss", "fc_ekf_gnss"),
    ("optical_flow", "fc_ekf_flow"),
]


@dataclass
class CapabilityManifest:
    airframe_name: str
    autopilot: dict
    frame_type: str
    motor_count: int
    battery_cells: int
    sensors: list[dict]
    unknown_devices: list[dict]
    estimator: str | None
    obstacle_sensor: str | None
    d_sense_m: float
    perception_latency_s: float
    detection_cameras: list[dict]
    max_tilt_deg: float
    missions: dict[str, dict] = field(default_factory=dict)
    warnings: list[str] = field(default_factory=list)

    def has(self, sensor_type: str) -> bool:
        return any(s["type"] == sensor_type for s in self.sensors)

    def to_dict(self) -> dict:
        return asdict(self)

    def save(self, path: str | Path) -> None:
        Path(path).write_text(yaml.safe_dump(self.to_dict(), sort_keys=False))


def load_descriptor(path: str | Path | None) -> dict:
    if path is None:
        return {}
    return yaml.safe_load(Path(path).read_text()) or {}


def _mission(allowed: bool, reason: str) -> dict:
    return {"allowed": bool(allowed), "reason": reason}


def gate_missions(m: CapabilityManifest, thrust_to_weight: float | None = None) -> dict[str, dict]:
    """The degradation table. Thrust-to-weight is only known after onboarding."""
    depth = m.has("depth_camera") or m.has("lidar_3d")
    gnss, thermal, lidar = m.has("gnss"), m.has("thermal"), m.has("lidar_3d")
    missions = {
        "indoor_search": _mission(depth, "needs a depth camera or 3D LiDAR" if not depth else "depth source present"),
        "outdoor_search": _mission(gnss, "needs GNSS" if not gnss else "GNSS present"),
        "high_speed": _mission(depth, "needs forward obstacle sensing" if not depth else "obstacle sensing present"),
        "night": _mission(thermal and (lidar or gnss),
                          "needs thermal + (LiDAR or GNSS)" if not (thermal and (lidar or gnss)) else "thermal + dark-capable navigation"),
    }
    if thrust_to_weight is None:
        missions["high_speed"]["reason"] += "; thrust-to-weight pending onboarding"
    else:
        if thrust_to_weight < 1.5:
            for k in missions:
                missions[k] = _mission(False, f"thrust-to-weight {thrust_to_weight:.2f} < 1.5 floor")
        elif thrust_to_weight < 2.0 and missions["high_speed"]["allowed"]:
            missions["high_speed"] = _mission(False, f"thrust-to-weight {thrust_to_weight:.2f} < 2.0 needed for aggressive flight")
    return missions


def discover(fi: FlightInterface, descriptor: dict | None = None) -> CapabilityManifest:
    descriptor = descriptor or {}
    warnings: list[str] = []
    version = fi.autopilot_version()
    params = fi.params()

    sensors, unknown = [], []
    for dev in fi.enumerate_devices():
        info = DRIVER_REGISTRY.get(dev["id"])
        if info is None:
            unknown.append(dev)
            warnings.append(f"unknown device {dev['id']} on {dev['bus']} - no plugin loaded")
            continue
        entry = {"device_id": dev["id"], "bus": dev["bus"], **{k: v for k, v in info.items() if k != "also"}}
        sensors.append(entry)
        for extra in info.get("also", []):
            sensors.append({"device_id": dev["id"], "bus": dev["bus"], "type": extra,
                            "driver": info["driver"], "hfov_deg": info.get("hfov_deg")})
    # cross-check GNSS between FC params and enumerated devices
    if params.get("SENS_GNSS_EN") and not any(s["type"] == "gnss" for s in sensors):
        sensors.append({"device_id": "fc:gnss", "bus": "fc", "type": "gnss", "driver": "fc_gnss"})

    # merge descriptor extrinsics by type (descriptor is optional)
    for d in descriptor.get("sensors", []) or []:
        for s in sensors:
            if s["type"] == d.get("type") and "extrinsics" not in s:
                s["extrinsics"] = d.get("extrinsics")
                s["frame"] = d.get("frame")
                break
        else:
            warnings.append(f"descriptor lists a {d.get('type')} that was not detected")

    airframe = descriptor.get("airframe", {}) or {}
    frame_type = params.get("FRAME_TYPE", "unknown")
    if airframe.get("geometry") and airframe["geometry"] != frame_type:
        warnings.append(f"descriptor geometry {airframe['geometry']} != flight-controller FRAME_TYPE {frame_type}; trusting FC")

    types = {s["type"] for s in sensors}
    estimator = next((est for t, est in ESTIMATOR_PRIORITY if t in types), None)
    obstacle = [s for s in sensors if s.get("obstacle_range_m")]
    best = max(obstacle, key=lambda s: s["obstacle_range_m"], default=None)

    m = CapabilityManifest(
        airframe_name=airframe.get("name", f"unnamed-{frame_type}"),
        autopilot=version,
        frame_type=frame_type,
        motor_count=int(params.get("MOT_COUNT", 0)),
        battery_cells=int(params.get("BAT_CELLS", 0)),
        sensors=sensors,
        unknown_devices=unknown,
        estimator=estimator,
        obstacle_sensor=best["driver"] if best else None,
        d_sense_m=float(best["obstacle_range_m"]) if best else 0.0,
        perception_latency_s=float(best.get("latency_s", 0.1)) if best else 0.0,
        detection_cameras=[{"type": s["type"], "driver": s["driver"], "hfov_deg": s.get("hfov_deg")}
                           for s in sensors if s["type"] in ("rgb_camera", "thermal")],
        max_tilt_deg=float((descriptor.get("limits") or {}).get("max_tilt_deg", 35.0)),
        warnings=warnings,
    )
    if not all(params.get(k, 0) for k in ("CAL_ACC_OK", "CAL_GYRO_OK")):
        m.warnings.append("IMU calibration missing - onboarding blocked")
    m.missions = gate_missions(m)
    return m
