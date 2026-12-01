"""Closed-loop flight helper shared by onboarding and the mission runner.

One ``cycle`` = read state -> controller -> runtime assurance -> send CTBR ->
wait for the next autonomy tick (100 Hz). Everything is logged so experiments
can plot it. Frames: world ENU, body FLU. SI units.
"""
from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np

from .assurance import RuntimeAssurance
from .control import Command, PositionController, Reference, yaw_of
from .flight_interface import FlightInterface, VehicleState
from .trajectory import Trajectory
from .vehicle_model import VehicleModel


@dataclass
class FlightLog:
    t: list[float] = field(default_factory=list)
    p: list[np.ndarray] = field(default_factory=list)
    v: list[np.ndarray] = field(default_factory=list)
    p_ref: list[np.ndarray] = field(default_factory=list)
    v_ref: list[np.ndarray] = field(default_factory=list)
    u: list[float] = field(default_factory=list)
    tilt: list[float] = field(default_factory=list)
    fallback: list[bool] = field(default_factory=list)
    v_max: list[float] = field(default_factory=list)
    d_hat: list[np.ndarray] = field(default_factory=list)
    tag: list[str] = field(default_factory=list)

    def arrays(self) -> dict[str, np.ndarray]:
        return {k: np.asarray(getattr(self, k)) for k in self.__dataclass_fields__}

    def __len__(self) -> int:
        return len(self.t)


class Pilot:
    def __init__(self, fi: FlightInterface, vm: VehicleModel, use_l1: bool = True,
                 v_max: float = 2.0, on_cycle: Callable[[VehicleState], None] | None = None):
        self.fi = fi
        self.ctl = PositionController(vm, use_l1=use_l1, dt=fi.companion_dt)
        self.ra = RuntimeAssurance(v_max=v_max, max_tilt_rad=vm.max_tilt_rad)
        self.log = FlightLog()
        self.on_cycle = on_cycle
        self.airborne = False
        self.z_ground: float | None = None
        self.v_max = v_max
        # Clamp achieved ground speed at v_max (missions). Off during onboarding, whose
        # manoeuvres deliberately fly before the speed limit is known.
        self.limit_speed = False
        self.tag = ""
        self.state = fi.get_state()

    @property
    def vm(self) -> VehicleModel:
        return self.ctl.vm

    def set_model(self, vm: VehicleModel, v_max: float | None = None) -> None:
        self.ctl.set_model(vm)
        self.ra.max_tilt_rad = vm.max_tilt_rad
        if v_max is not None:
            self.v_max = v_max
            self.ra.v_max = v_max

    # ------------------------------------------------------------------ core
    def _update_ground(self, s: VehicleState) -> None:
        if self.z_ground is None:
            self.z_ground = float(s.p[2])
        h = s.p[2] - self.z_ground
        if not self.airborne and h > 0.05:
            self.airborne = True
        elif self.airborne and h < 0.02 and abs(s.v[2]) < 0.05:
            self.airborne = False

    def _send(self, s: VehicleState, cmd: Command, ref: Reference | None) -> None:
        self.fi.send_ctbr(cmd.u, cmd.rates)
        lg = self.log
        lg.t.append(s.t)
        lg.p.append(s.p.copy())
        lg.v.append(s.v.copy())
        lg.p_ref.append(ref.p.copy() if ref is not None else np.full(3, np.nan))
        lg.v_ref.append(ref.v.copy() if ref is not None else np.full(3, np.nan))
        lg.u.append(cmd.u)
        lg.tilt.append(float(np.arccos(np.clip(s.R[2, 2], -1, 1))))
        lg.fallback.append(self.ra.tripped is not None)
        lg.v_max.append(self.v_max)
        lg.d_hat.append(self.ctl.l1.d_f.copy())
        lg.tag.append(self.tag)
        if self.on_cycle is not None:
            self.on_cycle(s)
        self.fi.wait_next_cycle()
        self.state = self.fi.get_state()

    def cycle(self, ref: Reference, assured: bool = True) -> Command:
        s = self.state
        self._update_ground(s)
        frozen = not self.airborne
        cmd = self.ctl.compute(s, ref, frozen=frozen)
        if assured and self.airborne:
            cmd = self.ra.select(self.ctl, s, ref, cmd)
        self._send(s, cmd, ref)
        return cmd

    def raw(self, u: float, rates: np.ndarray, ref: Reference | None = None) -> None:
        """Send a raw CTBR command (system-ID manoeuvres). The L1 still observes it."""
        s = self.state
        self._update_ground(s)
        self.ctl.l1.update(s.v, s.R, u, frozen=not self.airborne)
        self.ctl.last_u = u
        self._send(s, Command(u, np.asarray(rates, float), np.zeros(3), s.R[:, 2]), ref)

    def attitude(self, roll: float, pitch: float, yaw: float, z_ref: float) -> Command:
        s = self.state
        self._update_ground(s)
        cmd = self.ctl.attitude_mode(s, roll, pitch, yaw, z_ref, frozen=not self.airborne)
        self._send(s, cmd, None)
        return cmd

    # ------------------------------------------------------------------ helpers
    def hold(self, p, seconds: float, yaw: float | None = None) -> None:
        ref = Reference(p=np.asarray(p, float), yaw=yaw_of(self.state.R) if yaw is None else yaw)
        for _ in range(int(round(seconds / self.fi.companion_dt))):
            self.cycle(ref)

    @property
    def accel_lead(self) -> float:
        """How long a commanded acceleration takes to appear: transport latency, the
        rate loop and the attitude loop (all from the Vehicle Model)."""
        return self.ctl.lead

    def fly(self, traj: Trajectory, settle: float = 1.0,
            ref_hook: Callable[[float, Reference], Reference] | None = None) -> None:
        """Track a trajectory. The acceleration feed-forward is applied ``accel_lead``
        before the matching position/velocity reference (the p/v reference is delayed
        by the lead), so the achieved acceleration lines up with the plan."""
        t0 = self.state.t
        # Only a trajectory that starts at rest can be led: one that starts in motion
        # (a brake) must follow the current state from its first sample.
        lead = self.accel_lead if np.linalg.norm(traj.sample(0.0).v) < 1e-6 else 0.0
        n = int(round((traj.duration + lead + settle) / self.fi.companion_dt))
        for _ in range(n):
            tt = self.state.t - t0
            s = traj.sample(tt - lead)
            ref = Reference(p=s.p, v=s.v, a=traj.sample(tt).a, yaw=s.yaw,
                            v_limit=self.v_max if self.limit_speed else None)
            if ref_hook is not None:
                ref = ref_hook(self.state.t - t0, ref)
            self.cycle(ref)

    def land(self, descent: float = 0.5, timeout: float | None = None) -> None:
        s = self.state
        p = s.p.copy()
        yaw = yaw_of(s.R)
        t0 = s.t
        if timeout is None:
            timeout = (p[2] - (self.z_ground or 0.0)) / descent + 15.0
        while self.state.t - t0 < timeout:
            p[2] = max(self.z_ground - 0.5, p[2] - descent * self.fi.companion_dt)
            self.cycle(Reference(p=p.copy(), v=np.array([0, 0, -descent]), yaw=yaw), assured=False)
            if not self.airborne and self.state.t - t0 > 1.0:
                break
        for _ in range(50):
            self.raw(0.0, np.zeros(3))
        self.fi.disarm()
