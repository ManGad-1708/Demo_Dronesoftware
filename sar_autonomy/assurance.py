"""Runtime assurance, Simplex pattern (BUILD_PLAN 3.7).

The nominal (adaptive) controller is never trusted on its own. This monitor
watches tracking error, tilt, NaNs and estimator health. On a trip it latches,
switches to a simple fallback (hold the current position with halved gains and
zero velocity reference), logs the reason, and leaves the decision to resume,
return or land to the mission layer. Firmware failsafes stay on underneath.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .control import Command, Reference, tilt_of
from .flight_interface import VehicleState

FALLBACK_GAIN_SCALE = 0.5


@dataclass
class Trip:
    t: float
    reason: str


@dataclass
class RuntimeAssurance:
    v_max: float
    max_tilt_rad: float
    d_margin: float = 1.0
    error_time: float = 0.3
    tripped: Trip | None = None
    history: list[Trip] = field(default_factory=list)
    _err_since: float | None = None
    _hold_p: np.ndarray | None = None
    _hold_yaw: float = 0.0

    @property
    def pos_error_limit(self) -> float:
        return max(1.0, 0.5 * self.d_margin + 0.1 * self.v_max)

    def _trip(self, t: float, reason: str, state: VehicleState, ref: Reference) -> None:
        self.tripped = Trip(t, reason)
        self.history.append(self.tripped)
        p = state.p if np.all(np.isfinite(state.p)) else ref.p
        self._hold_p = np.array(p, float).copy()
        self._hold_yaw = ref.yaw

    def check(self, state: VehicleState, ref: Reference, cmd: Command | None) -> bool:
        """Returns True while the fallback must be used (latched until reset())."""
        if self.tripped is not None:
            return True
        t = state.t
        arrays = (state.p, state.v, state.R, state.w)
        if not all(np.all(np.isfinite(a)) for a in arrays):
            self._trip(t, "NaN in state", state, ref)
        elif cmd is not None and not cmd.finite():
            self._trip(t, "NaN in command", state, ref)
        elif not state.healthy:
            self._trip(t, "estimator unhealthy", state, ref)
        elif tilt_of(state.R) > 1.3 * self.max_tilt_rad:
            self._trip(t, f"tilt {np.degrees(tilt_of(state.R)):.1f} deg > 1.3 x max tilt", state, ref)
        else:
            err = float(np.linalg.norm(ref.p - state.p))
            if err > self.pos_error_limit:
                if self._err_since is None:
                    self._err_since = t
                elif t - self._err_since > self.error_time:
                    self._trip(t, f"position error {err:.2f} m > {self.pos_error_limit:.2f} m "
                                  f"for > {self.error_time} s", state, ref)
            else:
                self._err_since = None
        return self.tripped is not None

    def fallback_reference(self) -> Reference:
        assert self._hold_p is not None
        return Reference(p=self._hold_p.copy(), yaw=self._hold_yaw)

    def select(self, ctl, state: VehicleState, ref: Reference, nominal: Command) -> Command:
        """The command to send this cycle: nominal, or the Simplex fallback after a trip."""
        if not self.check(state, ref, nominal):
            return nominal
        return self.fallback_command(ctl, state)

    def fallback_command(self, ctl, state: VehicleState) -> Command:
        finite = all(np.all(np.isfinite(a)) for a in (state.p, state.v, state.R, state.w))
        if finite:
            cmd = ctl.compute(state, self.fallback_reference(), gain_scale=FALLBACK_GAIN_SCALE)
            if cmd.finite():
                return cmd
        # no usable state: hand over to the firmware's level hold at hover thrust
        return Command(ctl.vm.u_hover, np.zeros(3), np.zeros(3), np.array([0.0, 0.0, 1.0]))

    def reset(self) -> None:
        self.tripped = None
        self._err_since = None
        self._hold_p = None
