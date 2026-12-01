"""Ground-truth airframe definitions for the simulator.

These describe the *physical* drone. The autonomy software never reads these
objects directly: it only sees what the flight-controller parameters, device
enumeration and its own onboarding measurements reveal (see discovery.py and
onboarding.py). Tests compare what the software identified against these
true values.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

G = 9.81


@dataclass
class SensorSpec:
    """A physical sensor as it appears on the companion computer's buses."""

    bus: str          # "usb", "ethernet", "csi", "fc" (attached to the flight controller)
    device_id: str    # vendor:product style id the discovery registry matches on


@dataclass
class TrueAirframe:
    name: str
    frame: str                    # "quad_x", "hex_x", ...
    mass: float                   # kg
    inertia: np.ndarray           # (3,) principal moments, kg m^2
    rotor_xy: np.ndarray          # (n, 2) rotor positions in body frame (x fwd, y left), m
    spin: np.ndarray              # (n,) +1 = CCW seen from above, -1 = CW
    f_max: float                  # max thrust per motor, N
    k_m: float                    # yaw reaction torque per unit thrust, m
    motor_tau: float              # motor/ESC first-order time constant, s
    latency: float                # companion -> flight-controller command latency, s
    drag_quad: float              # quadratic drag coefficient, N / (m/s)^2
    sensors: list[SensorSpec] = field(default_factory=list)
    compute: str = "generic-arm64"
    battery_cells: int = 4

    @property
    def n_motors(self) -> int:
        return len(self.spin)

    @property
    def thrust_to_weight(self) -> float:
        return self.n_motors * self.f_max / (self.mass * G)

    @property
    def u_hover(self) -> float:
        """Normalised collective thrust needed to hover (thrust is linear in command)."""
        return self.mass * G / (self.n_motors * self.f_max)


def ring_geometry(n: int, arm: float, start_deg: float) -> tuple[np.ndarray, np.ndarray]:
    """Rotors evenly spaced on a circle with alternating spin directions."""
    ang = np.deg2rad(start_deg + 360.0 / n * np.arange(n))
    xy = arm * np.c_[np.cos(ang), np.sin(ang)]
    spin = np.array([1.0 if i % 2 == 0 else -1.0 for i in range(n)])
    return xy, spin


def drone_a() -> TrueAirframe:
    """Drone A: small, light 250-class quad with a depth camera. Indoor search."""
    xy, spin = ring_geometry(4, arm=0.125, start_deg=45.0)
    return TrueAirframe(
        name="drone_a_small_quad",
        frame="quad_x",
        mass=0.65,
        inertia=np.array([0.0025, 0.0025, 0.0045]),
        rotor_xy=xy,
        spin=spin,
        f_max=6.5,
        k_m=0.012,
        motor_tau=0.02,
        latency=0.03,
        drag_quad=0.008,
        sensors=[
            SensorSpec("usb", "8086:0b07"),   # Intel RealSense D435 (depth + RGB)
            SensorSpec("usb", "046d:0892"),   # generic UVC RGB camera
        ],
        compute="jetson-orin-nano",
        battery_cells=4,
    )


def drone_b() -> TrueAirframe:
    """Drone B: larger, heavier 650-class hexacopter with LiDAR, thermal and GNSS. Outdoor search."""
    xy, spin = ring_geometry(6, arm=0.33, start_deg=30.0)
    return TrueAirframe(
        name="drone_b_heavy_hex",
        frame="hex_x",
        mass=4.2,
        inertia=np.array([0.09, 0.09, 0.16]),
        rotor_xy=xy,
        spin=spin,
        f_max=13.0,
        k_m=0.016,
        motor_tau=0.05,
        latency=0.06,
        drag_quad=0.06,
        sensors=[
            SensorSpec("ethernet", "livox:mid360"),  # 3D LiDAR
            SensorSpec("usb", "09cb:4007"),           # FLIR Boson thermal
            SensorSpec("usb", "046d:0892"),           # generic UVC RGB camera
            SensorSpec("fc", "gnss:ublox-m9n"),       # GNSS on the flight controller
        ],
        compute="jetson-orin-nx",
        battery_cells=6,
    )
