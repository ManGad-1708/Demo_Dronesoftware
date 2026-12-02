"""Automatic onboarding: system identification of an unknown airframe (BUILD_PLAN 1.5).

Sequence: (a) ground checks, (b) liftoff ramp -> first u_hover guess, (c) hover
-> u_hover, (d) rate doublets -> tau_rate and latency, (e) climb pulse ->
u_hover cross-check, (f) level dash -> drag_k, (g) envelope ramp -> speed cap.
(h) ``fingerprint`` is the short pre-flight check on later boots.

Only what the flight interface exposes is used: FC parameters, the state
estimate and the commands we send. Frames: world ENU, body FLU. SI units.
"""
from __future__ import annotations

import math
import multiprocessing as mp
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field

import numpy as np

from .control import Reference, rot_from_b3_yaw, yaw_of
from .discovery import CapabilityManifest, gate_missions
from .flight_interface import FlightInterface
from .governor import speed_limit
from .pilot import Pilot
from .trajectory import BrakeProfile, Limits, Trajectory
from .vehicle_model import G, VehicleModel

GEOMETRY_MOTORS = {"quad_x": 4, "quad_plus": 4, "hex_x": 6, "hex_plus": 6, "octo_x": 8,
                   "octo_plus": 8, "coax_x8": 8, "y6": 6}
FINGERPRINT_THRESHOLD = 0.08
ENVELOPE_STEPS = (0.3, 0.6, 0.8)
ENVELOPE_MAX_ERR = 0.5


# --------------------------------------------------------------------------- fitting
def first_order_delay_response(t: np.ndarray, steps: list[tuple[float, float]], d: float, tau: float) -> np.ndarray:
    """Unit-gain response to a sum of steps (t_i, delta_i) of a first-order + delay system."""
    y = np.zeros_like(t)
    for ti, di in steps:
        x = t - ti - d
        y += di * np.where(x > 0, 1.0 - np.exp(-np.clip(x, 0, None) / tau), 0.0)
    return y


def fit_first_order_delay(t: np.ndarray, y: np.ndarray, steps: list[tuple[float, float]],
                          d_grid: np.ndarray | None = None, tau_grid: np.ndarray | None = None) -> dict:
    """Grid search over delay d and time constant tau; gain K by linear least squares.

    Model: y(t) = y0 + K * sum_i delta_i * (1 - exp(-(t - t_i - d) / tau)),  t > t_i + d
    """
    d_grid = np.arange(0.0, 0.2001, 0.0025) if d_grid is None else d_grid
    tau_grid = np.geomspace(0.005, 0.5, 120) if tau_grid is None else tau_grid
    y0 = float(np.mean(y[t < steps[0][0]])) if np.any(t < steps[0][0]) else 0.0
    yy = y - y0
    best = {"sse": math.inf}
    for d in d_grid:
        for tau in tau_grid:
            h = first_order_delay_response(t, steps, d, tau)
            hh = float(h @ h)
            if hh < 1e-12:
                continue
            k = float(h @ yy) / hh
            sse = float(np.sum((yy - k * h) ** 2))
            if sse < best["sse"]:
                best = {"sse": sse, "d": float(d), "tau": float(tau), "K": k}
    best["rmse"] = math.sqrt(best["sse"] / len(t))
    return best


def second_order_step(x: np.ndarray, wn: float, zeta: float) -> np.ndarray:
    """Unit step response of wn^2 / (s^2 + 2 zeta wn s + wn^2); 0 for x <= 0. zeta != 1."""
    r = np.sqrt(complex(zeta * zeta - 1.0))
    s1, s2 = -wn * (zeta - r), -wn * (zeta + r)
    xc = np.clip(x, 0.0, None)
    h = 1.0 + (s2 * np.exp(s1 * xc) - s1 * np.exp(s2 * xc)) / (s1 - s2)
    return np.where(x > 0, h.real, 0.0)


def fit_second_order_delay(t: np.ndarray, y: np.ndarray, steps: list[tuple[float, float]],
                           d_grid: np.ndarray | None = None, wn_grid: np.ndarray | None = None,
                           zeta_grid: np.ndarray | None = None) -> dict:
    """Grid search over delay d, natural frequency wn and damping zeta; gain K by least squares.

    The firmware's rate loop closes around a motor lag, so the body-rate response is
    second order. ``tau`` returned is its equivalent first-order constant 2 zeta / wn
    (= 1 / rate-loop bandwidth). A first-order fit would push the motor lag into the
    delay and overestimate latency (BUILD_PLAN 1.5).
    """
    d_grid = np.arange(0.0, 0.2001, 0.0025) if d_grid is None else d_grid
    wn_grid = np.geomspace(4.0, 200.0, 70) if wn_grid is None else wn_grid
    zeta_grid = np.array([0.35, 0.45, 0.55, 0.62, 0.7, 0.78, 0.86, 0.95, 1.05, 1.2, 1.5, 2.0]) \
        if zeta_grid is None else zeta_grid
    y0 = float(np.mean(y[t < steps[0][0]])) if np.any(t < steps[0][0]) else 0.0
    yy = y - y0
    best = {"sse": math.inf}
    for wn in wn_grid:
        for z in zeta_grid:
            H = np.zeros((len(d_grid), len(t)))
            for ti, di in steps:
                H += di * second_order_step(t[None, :] - ti - d_grid[:, None], wn, z)
            hh = np.einsum("ij,ij->i", H, H)
            ok = hh > 1e-12
            k = np.where(ok, H @ yy / np.where(ok, hh, 1.0), 0.0)
            sse = np.sum((yy[None, :] - k[:, None] * H) ** 2, axis=1)
            sse[~ok] = np.inf
            i = int(np.argmin(sse))
            if sse[i] < best["sse"]:
                best = {"sse": float(sse[i]), "d": float(d_grid[i]), "wn": float(wn), "zeta": float(z),
                        "K": float(k[i]), "tau": float(2.0 * z / wn)}
    best["rmse"] = math.sqrt(best["sse"] / len(t))
    return best


def fit_doublet(t: np.ndarray, y: np.ndarray, steps: list[tuple[float, float]]) -> tuple[dict, dict]:
    """Both rate-response fits for one doublet (a top-level function so a worker process can run it)."""
    return fit_second_order_delay(t, y, steps), fit_first_order_delay(t, y, steps)


_POOL: ProcessPoolExecutor | None = None


def _pool() -> ProcessPoolExecutor:
    """One spawned worker process, created on first use and reused (spawn, not fork: the flight
    interface process runs ROS / Gazebo threads that must not be duplicated)."""
    global _POOL
    if _POOL is None:
        _POOL = ProcessPoolExecutor(max_workers=1, mp_context=mp.get_context("spawn"))
    return _POOL


def fit_drag(acc: np.ndarray, R: np.ndarray, v: np.ndarray) -> dict:
    """Least squares a_drag_h = -k |v| v_h, with the thrust inferred from the vertical balance."""
    b3 = R[:, :, 2]
    thrust = (acc[:, 2] + G) / b3[:, 2]                  # specific thrust, m/s^2
    a_drag_h = acc[:, :2] - thrust[:, None] * b3[:, :2]
    s = np.linalg.norm(v, axis=1)[:, None] * v[:, :2]    # |v| v_h
    k = -float(np.sum(a_drag_h * s)) / float(np.sum(s * s))
    resid = a_drag_h + k * s
    return {"k": k, "rmse": float(np.sqrt(np.mean(np.sum(resid ** 2, axis=1)))),
            "v_peak": float(np.max(np.linalg.norm(v[:, :2], axis=1)))}


# --------------------------------------------------------------------------- result
@dataclass
class OnboardingResult:
    vm: VehicleModel
    ok: bool
    ground: dict = field(default_factory=dict)
    u_liftoff_guess: float = math.nan
    u_hover_hover: float = math.nan
    u_hover_pulse: float = math.nan
    rate_fits: list[dict] = field(default_factory=list)
    drag: dict = field(default_factory=dict)
    envelope: list[dict] = field(default_factory=list)
    v_max: float = math.nan
    high_speed_allowed: bool = False
    warnings: list[str] = field(default_factory=list)
    duration_s: float = 0.0


class Onboarding:
    def __init__(self, fi: FlightInterface, manifest: CapabilityManifest, descriptor: dict | None = None,
                 altitude: float = 1.5, use_l1: bool = True, on_cycle=None):
        self.fi = fi
        self.manifest = manifest
        self.descriptor = descriptor or {}
        self.alt = altitude
        self.vm = VehicleModel.defaults(manifest)
        self.pilot = Pilot(fi, self.vm, use_l1=use_l1, v_max=2.0, on_cycle=on_cycle)
        self.home: np.ndarray | None = None
        self.yaw0 = 0.0
        if getattr(fi, "realtime", False):
            # Start the fit worker now, on the ground: spawning it inside the first submit() blocked
            # the control loop for ~0.25 s in flight (a 25-cycle hole in the setpoint stream).
            _pool().submit(abs, 0).result()

    # ------------------------------------------------------------------ (a)
    def ground_checks(self) -> dict:
        p = self.fi.params()
        airframe = self.descriptor.get("airframe", {}) or {}
        expected = GEOMETRY_MOTORS.get(airframe.get("geometry", ""), None)
        checks = {
            "imu_calibrated": bool(p.get("CAL_ACC_OK") and p.get("CAL_GYRO_OK")),
            "mag_calibrated": bool(p.get("CAL_MAG_OK")),
            "motor_count": int(p.get("MOT_COUNT", 0)),
            "motor_count_matches_descriptor": expected is None or expected == int(p.get("MOT_COUNT", 0)),
            "battery_cells": int(p.get("BAT_CELLS", 0)),
            # The props-off motor-order test (MAV_CMD_DO_MOTOR_TEST) needs an operator to
            # watch the props; the simulator has no such interface, so it is recorded as skipped.
            "motor_order_test": "skipped (operator step on real hardware)",
        }
        checks["passed"] = (checks["imu_calibrated"] and checks["motor_count"] > 0
                            and checks["motor_count_matches_descriptor"])
        return checks

    # ------------------------------------------------------------------ (b)
    def liftoff_ramp(self, rate: float = 0.25) -> float:
        pl = self.pilot
        self.fi.arm()
        s = pl.state
        self.home = s.p.copy()
        self.yaw0 = yaw_of(s.R)
        pl.z_ground = float(s.p[2])
        level = rot_from_b3_yaw(np.array([0.0, 0.0, 1.0]), self.yaw0)
        u = 0.0
        while u < 0.95:
            u += rate * self.fi.companion_dt
            rates = pl.ctl._attitude(pl.state, level, 1.0)
            pl.raw(u, rates)
            if pl.state.p[2] - self.home[2] > 0.05:
                return u
        raise RuntimeError("no liftoff at u = 0.95: thrust-to-weight below the floor")

    # ------------------------------------------------------------------ (c)
    def hover_identify(self, hover_s: float = 6.0, window_s: float = 3.0) -> float:
        pl = self.pilot
        target = self.home + np.array([0.0, 0.0, self.alt])
        # catch: at liftoff detection the drone is already climbing; brake that first
        s = pl.state
        if np.linalg.norm(s.v) > 0.05:
            pl.tag = "catch"
            pl.fly(BrakeProfile(s.p.copy(), s.v.copy(), 1.0, self.yaw0), settle=0.5)
        climb = Trajectory([pl.state.p.copy(), target], Limits(v_h=0.5, a_h=0.5, v_v=0.5, a_v=0.5), yaw0=self.yaw0)
        pl.tag = "climb"
        pl.fly(climb, settle=0.0)
        return self._hover_measure(target, hover_s, window_s, tag="hover")

    def _hover_measure(self, target, hover_s, window_s, tag) -> float:
        pl = self.pilot
        pl.tag = tag
        n0 = len(pl.log)
        pl.hold(target, hover_s, yaw=self.yaw0)
        k = round(window_s / self.fi.companion_dt)
        u = np.array(pl.log.u[n0:][-k:])
        r33 = np.cos(np.array(pl.log.tilt[n0:][-k:]))
        return float(np.mean(u * r33))

    # ------------------------------------------------------------------ (d)
    def rate_doublets(self, amp: float = 1.0, half: float = 0.25) -> list[dict]:
        pl = self.pilot
        fits = []
        target = self.home + np.array([0.0, 0.0, self.alt])
        for axis in (0, 1):
            pl.hold(target, 1.5, yaw=self.yaw0)
            pl.tag = f"doublet_{'roll' if axis == 0 else 'pitch'}"
            t, w = [], []
            t_s = pl.state.t
            total = 2 * half + 0.35
            while pl.state.t - t_s < total - 1e-9:
                tau = pl.state.t - t_s
                r = np.zeros(3)
                if tau < half:
                    r[axis] = amp
                elif tau < 2 * half:
                    r[axis] = -amp
                u = self.vm.u_hover / max(pl.state.R[2, 2], 0.5)
                t.append(pl.state.t)
                w.append(pl.state.w[axis])
                pl.raw(u, r)
            pl.tag = "recover"
            for _ in range(int(0.5 / self.fi.companion_dt)):
                pl.attitude(0.0, 0.0, self.yaw0, target[2])
            self._brake_and_return(target)
            # fit once the vehicle is back in a hover (the fits take ~1 s of CPU)
            tt, ww = np.array(t), np.array(w)
            steps = [(t_s, amp), (t_s + half, -2 * amp), (t_s + 2 * half, amp)]
            fit, first = self._compute_holding(target, fit_doublet, tt, ww, steps)
            fit["first_order"] = first
            fit["axis"] = "roll" if axis == 0 else "pitch"
            fits.append(fit)
        return fits

    def _compute_holding(self, target: np.ndarray, fn, *args):
        """Run an identification fit without starving the control loop. On a real-time vehicle
        (``fi.realtime``: PX4, hardware) the fit runs in a worker *process* while the pilot keeps
        holding ``target``: a paused setpoint stream makes PX4 leave offboard, and a worker thread
        is not enough because it competes with the control loop for Python's GIL (it caused
        0.1-0.3 s setpoint gaps in SITL). The lock-stepped simulators stand still while Python
        computes, so there it runs inline and stays deterministic."""
        if not getattr(self.fi, "realtime", False):
            return fn(*args)
        fut = _pool().submit(fn, *args)
        self.pilot.tag = "hold_compute"
        t_end = time.monotonic() + 60.0
        while not fut.done():
            if time.monotonic() > t_end:
                raise OnboardingAborted("identification fit did not finish in 60 s")
            self.pilot.cycle(Reference(p=target.copy(), yaw=self.yaw0))
        return fut.result()

    # ------------------------------------------------------------------ (e)
    def climb_pulse(self, duration: float = 0.3) -> float:
        pl = self.pilot
        vm = self.vm
        target = self.home + np.array([0.0, 0.0, self.alt])
        pl.hold(target, 1.0, yaw=self.yaw0)
        u = min(0.85, 1.6 * vm.u_hover)
        level = rot_from_b3_yaw(np.array([0.0, 0.0, 1.0]), self.yaw0)
        pl.tag = "climb_pulse"
        t_s = pl.state.t
        t_end = t_s + duration + vm.latency + 0.05
        ts, az, r33 = [], [], []
        while pl.state.t < t_end:
            s = pl.state
            ts.append(s.t)
            az.append(s.acc_w[2])
            r33.append(s.R[2, 2])
            uu = u if s.t - t_s < duration else vm.u_hover
            pl.raw(uu, pl.ctl._attitude(s, level, 1.0))
        ts, az, r33 = np.array(ts), np.array(az), np.array(r33)
        lo = t_s + vm.latency + 2.0 * vm.tau_rate
        hi = t_s + duration + vm.latency
        m = (ts >= lo) & (ts < hi)
        if m.sum() < 3:
            m = (ts >= t_s + vm.latency) & (ts < hi)
        a = float(np.mean(az[m]))
        uh = u * float(np.mean(r33[m])) * G / (a + G)
        pl.tag = "recover"
        for _ in range(int(1.0 / self.fi.companion_dt)):
            pl.attitude(0.0, 0.0, self.yaw0, pl.state.p[2])
        self._brake_and_return(target)
        return uh

    # ------------------------------------------------------------------ (f)
    def level_dash(self, tilt_deg: float = 15.0, duration: float = 2.5) -> dict:
        pl = self.pilot
        target = self.home + np.array([0.0, 0.0, self.alt])
        pl.hold(target, 1.0, yaw=self.yaw0)
        pl.tag = "dash"
        t_s = pl.state.t
        acc, Rs, vs, ts = [], [], [], []
        while pl.state.t - t_s < duration:
            s = pl.state
            ts.append(s.t)
            acc.append(s.acc_w.copy())
            Rs.append(s.R.copy())
            vs.append(s.v.copy())
            pl.attitude(0.0, math.radians(tilt_deg), self.yaw0, target[2])
        ts = np.array(ts)
        m = ts > t_s + 0.6                          # skip the tilt-up transient
        fit = fit_drag(np.array(acc)[m], np.array(Rs)[m], np.array(vs)[m])
        self._brake_and_return(target)
        return fit

    def _brake_and_return(self, target: np.ndarray) -> None:
        """Decelerate along the current velocity at half the lateral limit, then fly home."""
        pl = self.pilot
        pl.tag = "level_out"
        for _ in range(round(pl.accel_lead / self.fi.companion_dt)):
            pl.attitude(0.0, 0.0, self.yaw0, pl.state.p[2])
        pl.tag = "brake"
        s = pl.state
        v0 = s.v.copy()
        v0[2] = 0.0
        if np.linalg.norm(v0) > 0.05:
            pl.fly(BrakeProfile(s.p.copy(), v0, planning_accel(self.vm), self.yaw0), settle=1.0)
        pl.tag = "return"
        lim = Limits(v_h=2.0, a_h=0.5 * self.vm.a_max_lat, v_v=0.5, a_v=0.5)
        pl.fly(Trajectory([pl.state.p.copy(), target], lim, yaw0=self.yaw0), settle=1.0)

    # ------------------------------------------------------------------ (g)
    def envelope_ramp(self, v_max: float) -> tuple[float, list[dict]]:
        pl = self.pilot
        target = self.home + np.array([0.0, 0.0, self.alt])
        a_plan = planning_accel(self.vm)
        heading = np.array([math.cos(self.yaw0), math.sin(self.yaw0), 0.0])
        results, cap = [], math.inf
        for f in ENVELOPE_STEPS:
            v = f * v_max
            length = float(np.clip(v * v / a_plan + 2.0 * v, 6.0, 60.0))
            traj = Trajectory([target, target + heading * length, target], Limits(v_h=v, a_h=a_plan),
                              yaw0=self.yaw0)
            pl.tag = f"envelope_{int(f * 100)}"
            n0 = len(pl.log)
            pl.fly(traj, settle=1.5)
            p = np.array(pl.log.p[n0:])
            pr = np.array(pl.log.p_ref[n0:])
            vv = np.linalg.norm(np.array(pl.log.v[n0:])[:, :2], axis=1)
            err = float(np.max(np.linalg.norm(p - pr, axis=1)))
            passed = err < ENVELOPE_MAX_ERR and pl.ra.tripped is None
            results.append({"fraction": f, "v_cmd": v, "max_err": err, "v_peak": float(vv.max()),
                            "passed": passed})
            if not passed:
                prev = [r for r in results if r["passed"]]
                cap = prev[-1]["v_cmd"] if prev else 0.0
                if pl.ra.tripped is not None:
                    results[-1]["trip"] = pl.ra.tripped.reason
                    pl.hold(pl.ra.fallback_reference().p, 2.0, yaw=self.yaw0)
                    pl.ra.reset()
                self._brake_and_return(target)
                break
        return cap, results

    # ------------------------------------------------------------------ full run
    def _abort_if_tripped(self, step: str) -> None:
        if self.pilot.ra.tripped is not None:
            raise OnboardingAborted(f"runtime assurance tripped during {step}: {self.pilot.ra.tripped.reason}")

    def run(self, land: bool = True) -> OnboardingResult:
        res = OnboardingResult(vm=self.vm, ok=False)
        t_start = self.pilot.state.t
        res.ground = self.ground_checks()
        if not res.ground["passed"]:
            res.warnings.append(f"ground checks failed: {res.ground}")
            return res
        try:
            self._identify(res)
        except (OnboardingAborted, RuntimeError) as e:
            res.warnings.append(str(e))
            res.vm = self.vm
            if land and self.pilot.airborne:
                self.pilot.land()
            res.duration_s = self.pilot.state.t - t_start
            return res
        if land:
            self.pilot.tag = "land"
            self.pilot.fly(Trajectory([self.pilot.state.p.copy(), self.home + np.array([0, 0, self.alt])],
                                      Limits(1.5, 1.0), yaw0=self.yaw0), settle=0.5)
            self.pilot.land()
        res.duration_s = self.pilot.state.t - t_start
        return res

    def _identify(self, res: OnboardingResult) -> None:
        res.u_liftoff_guess = self.liftoff_ramp()
        self._update(u_hover=res.u_liftoff_guess, confidence="partial")

        res.u_hover_hover = self.hover_identify()
        self._abort_if_tripped("hover")
        self._update(u_hover=res.u_hover_hover)

        res.rate_fits = self.rate_doublets()
        self._abort_if_tripped("rate doublets")
        self._update(latency=float(np.median([f["d"] for f in res.rate_fits])),
                     tau_rate=float(np.median([f["tau"] for f in res.rate_fits])))

        res.u_hover_pulse = self.climb_pulse()
        self._abort_if_tripped("climb pulse")
        mismatch = abs(res.u_hover_pulse / res.u_hover_hover - 1.0)
        if mismatch > 0.10:
            res.warnings.append(f"climb-pulse u_hover {res.u_hover_pulse:.3f} differs from hover "
                                f"{res.u_hover_hover:.3f} by {mismatch:.0%}")

        res.drag = self.level_dash()
        self._abort_if_tripped("level dash")
        self._update(drag_k=max(res.drag["k"], 1e-4))

        missions = gate_missions(self.manifest, thrust_to_weight=self.vm.thrust_to_weight)
        res.high_speed_allowed = missions["high_speed"]["allowed"]
        lim = speed_limit(self.vm, res.high_speed_allowed)
        self.pilot.set_model(self.vm, v_max=lim.v_max)
        cap, res.envelope = self.envelope_ramp(lim.v_max)
        self._update(envelope_v_max=cap)
        res.v_max = speed_limit(self.vm, res.high_speed_allowed).v_max
        self.vm.stamp("identified")
        res.vm = self.vm
        res.ok = all(r["passed"] for r in res.envelope)
        if not res.ok:
            res.warnings.append(f"envelope capped at {cap:.2f} m/s")

    def _update(self, **changes) -> None:
        tilt = self.manifest.max_tilt_deg
        self.vm = self.vm.copy(tilt_limit_deg=tilt, **changes)
        self.pilot.set_model(self.vm)


class OnboardingAborted(RuntimeError):
    pass


def planning_accel(vm: VehicleModel) -> float:
    """Acceleration the trajectory planner may use: half the lateral limit, leaving the
    other half for feedback and disturbance rejection."""
    return 0.5 * vm.a_max_lat


# --------------------------------------------------------------------------- (h)
@dataclass
class FingerprintResult:
    u_hover_measured: float
    u_hover_stored: float
    mismatch: float
    passed: bool
    reidentified: dict | None = None
    vm: VehicleModel | None = None


def fingerprint(fi: FlightInterface, manifest: CapabilityManifest, stored: VehicleModel,
                threshold: float = FINGERPRINT_THRESHOLD, altitude: float = 1.5, land: bool = True,
                on_cycle=None) -> FingerprintResult:
    """Pre-flight check on every boot: 5 s hover with the stored model, compare u_hover.
    A mismatch above ``threshold`` (new payload, damaged prop, other battery) re-runs
    steps (c)-(e) and returns the updated model."""
    ob = Onboarding(fi, manifest, altitude=altitude, on_cycle=on_cycle)
    ob.vm = stored.copy()
    ob.pilot.set_model(ob.vm)
    pl = ob.pilot
    fi.arm()
    ob.home = pl.state.p.copy()
    ob.yaw0 = yaw_of(pl.state.R)
    pl.z_ground = float(ob.home[2])
    target = ob.home + np.array([0.0, 0.0, altitude])
    pl.tag = "fp_takeoff"
    pl.fly(Trajectory([ob.home.copy(), target], Limits(0.5, 0.5, 0.7, 0.7), yaw0=ob.yaw0), settle=0.0)
    u_meas = ob._hover_measure(target, 5.0, 3.0, tag="fingerprint")
    mismatch = abs(u_meas / stored.u_hover - 1.0)
    out = FingerprintResult(u_meas, stored.u_hover, mismatch, mismatch <= threshold, vm=stored)
    if not out.passed:
        ob._update(u_hover=u_meas, confidence="partial")
        uh = ob._hover_measure(target, 6.0, 3.0, tag="reid_hover")
        ob._update(u_hover=uh)
        fits = ob.rate_doublets()
        ob._update(latency=float(np.median([f["d"] for f in fits])),
                   tau_rate=float(np.median([f["tau"] for f in fits])))
        up = ob.climb_pulse()
        ob.vm.stamp("identified")
        out.reidentified = {"u_hover_hover": uh, "u_hover_pulse": up, "rate_fits": fits}
        out.vm = ob.vm
    if land:
        pl.land()
    return out
