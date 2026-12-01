"""Speed governor (BUILD_PLAN 3.6).

The drone must always be able to stop inside what it can currently see:

    v t_react + v^2 / (2 a_brake) <= d_sense - d_margin

All inputs come from the Vehicle Model, so better sensors, more thrust and lower
latency raise the limit automatically. SI units.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .vehicle_model import G, VehicleModel

D_MARGIN = 1.0           # m
NO_HIGH_SPEED_CAP = 5.0  # m/s cruise cap when the high_speed mode is gated off


def attitude_gain(vm: VehicleModel) -> float:
    """Attitude P gain, rad/s per rad (BUILD_PLAN 3.4)."""
    return float(min(12.0, max(2.0, 1.0 / (2.5 * (vm.tau_rate + vm.latency)))))


def stopping_speed(d_avail: float, a_brake: float, t_react: float) -> float:
    """Largest v with v t_react + v^2/(2 a_brake) <= d_avail."""
    if d_avail <= 0.0 or a_brake <= 0.0:
        return 0.0
    return a_brake * (-t_react + math.sqrt(t_react ** 2 + 2.0 * d_avail / a_brake))


@dataclass
class SpeedLimit:
    v_max: float
    v_stop: float        # stopping-distance limit
    v_drag: float        # 80 % of the drag-limited top speed at max tilt
    v_envelope: float    # from the onboarding envelope ramp
    v_mode: float        # 5 m/s when high_speed is gated off
    t_react: float
    a_brake: float
    d_sense: float
    binding: str         # which term sets v_max


def speed_limit(
    vm: VehicleModel,
    high_speed_allowed: bool,
    d_sense: float | None = None,
    d_margin: float = D_MARGIN,
    obstacle_free: bool = False,
) -> SpeedLimit:
    """v_max for the current model. ``d_sense`` overrides the model's value (live update).

    ``obstacle_free`` is for flight above obstacle height outdoors, where the
    stopping-distance term does not apply (the other caps still do).
    """
    d = vm.d_sense if d_sense is None else d_sense
    k_att = attitude_gain(vm)
    t_react = vm.latency + vm.perception_latency + 1.0 / k_att
    a_brake = vm.a_max_lat
    v_stop = math.inf if obstacle_free else stopping_speed(d - d_margin, a_brake, t_react)
    tilt = vm.max_tilt_rad
    v_drag = 0.8 * math.sqrt(G * math.tan(tilt) / vm.drag_k) if vm.drag_k > 0 else math.inf
    v_mode = math.inf if high_speed_allowed else NO_HIGH_SPEED_CAP
    terms = {"stopping distance": v_stop, "drag": v_drag, "envelope": vm.envelope_v_max, "mode cap": v_mode}
    binding = min(terms, key=terms.get)
    return SpeedLimit(
        v_max=float(terms[binding]), v_stop=v_stop, v_drag=v_drag, v_envelope=vm.envelope_v_max,
        v_mode=v_mode, t_react=t_react, a_brake=a_brake, d_sense=d, binding=binding,
    )
