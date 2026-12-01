"""Vehicle Model: what onboarding measured about the airframe (BUILD_PLAN 3.3).

Every controller gain, speed limit and mission parameter is computed from this
object, never from hard-coded airframe numbers.

Frames: world ENU, body FLU. SI units.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, fields
from datetime import datetime, timezone
from pathlib import Path

import yaml

G = 9.81
DEFAULT_TILT_LIMIT_DEG = 20.0
U_MAX_USABLE = 0.85     # leave 15 % collective headroom for attitude control
U_MAX_CLIMB = 0.9


@dataclass
class VehicleModel:
    # --- measured (conservative defaults before onboarding) ---------------
    u_hover: float = 0.5                 # normalised collective thrust at hover
    tau_rate: float = 0.1                # body-rate response time constant, s
    latency: float = 0.1                 # companion -> FC -> response delay, s
    drag_k: float = 0.05                 # quadratic drag per unit mass, 1/m
    # --- from the manifest / descriptor ------------------------------------
    tilt_limit_deg: float = DEFAULT_TILT_LIMIT_DEG
    d_sense: float = 0.0                 # effective obstacle range, m
    perception_latency: float = 0.1      # obstacle-sensor delay, s
    # --- optional / envelope / metadata ------------------------------------
    mass_est: float | None = None        # only if per-motor max thrust is known
    envelope_v_max: float = math.inf     # speed cap after the envelope ramp, m/s
    identified_at: str | None = None
    confidence: str = "default"          # default | partial | identified
    airframe_name: str = ""

    # --- derived fields (BUILD_PLAN 3.3) -----------------------------------
    @property
    def thrust_to_weight(self) -> float:
        return 1.0 / self.u_hover

    @property
    def a_max_up(self) -> float:
        return max(0.0, G * (U_MAX_CLIMB / self.u_hover - 1.0))

    @property
    def max_tilt_rad(self) -> float:
        thrust_tilt = math.acos(min(1.0, self.u_hover / U_MAX_USABLE))
        return min(math.radians(self.tilt_limit_deg), thrust_tilt)

    @property
    def a_max_lat(self) -> float:
        return 0.7 * G * math.tan(self.max_tilt_rad)

    # --- construction --------------------------------------------------------
    @classmethod
    def defaults(cls, manifest=None) -> "VehicleModel":
        """Conservative model used before onboarding. Sensor numbers come from the manifest."""
        vm = cls()
        if manifest is not None:
            vm.airframe_name = manifest.airframe_name
            vm.d_sense = float(manifest.d_sense_m)
            vm.perception_latency = float(manifest.perception_latency_s or 0.1)
        return vm

    def stamp(self, confidence: str = "identified") -> None:
        self.identified_at = datetime.now(timezone.utc).isoformat(timespec="seconds")
        self.confidence = confidence

    def copy(self, **changes) -> "VehicleModel":
        d = {f.name: getattr(self, f.name) for f in fields(self)}
        d.update(changes)
        return VehicleModel(**d)

    # --- serialisation -------------------------------------------------------
    def to_dict(self, derived: bool = True) -> dict:
        d = asdict(self)
        if derived:
            d["derived"] = {
                "thrust_to_weight": self.thrust_to_weight,
                "a_max_up": self.a_max_up,
                "max_tilt_deg": math.degrees(self.max_tilt_rad),
                "a_max_lat": self.a_max_lat,
            }
        return d

    def save(self, path: str | Path) -> None:
        Path(path).write_text(yaml.safe_dump(self.to_dict(), sort_keys=False), encoding="utf-8")

    @classmethod
    def load(cls, path: str | Path) -> "VehicleModel":
        d = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
        d.pop("derived", None)
        names = {f.name for f in fields(cls)}
        return cls(**{k: v for k, v in d.items() if k in names})
