"""Random-airframe stress test (BUILD_PLAN task 1.9).

N random quads, hexes and octos with randomised mass, arm length, motor
constants, motor lag, latency, drag and sensor suite (thrust-to-weight in
[1.6, 5]). Each one gets the same code: discover -> onboard -> fly the common
course. Success = onboarding accepted, u_hover within 5 % of truth, and the
course flown with zero runtime-assurance trips.

    python experiments/random_airframes.py [--n 20] [--seed 0] [--workers 7] [--backend numpy|mujoco|px4]

``--backend px4`` (Linux / ROS 2, see experiments/px4_sitl.py) flies each airframe on PX4 SITL + Gazebo,
one at a time.
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sar_autonomy.discovery import discover, gate_missions
from sar_autonomy.flight_interface import SimFlightInterface
from sar_autonomy.missions import MissionRunner, common_rectangle
from sar_autonomy.onboarding import Onboarding
from sar_autonomy.sim import (
    G,
    MultirotorSim,
    SensorSpec,
    SimFirmware,
    TrueAirframe,
    ring_geometry,
)

FRAMES = {4: ("quad_x", 45.0), 6: ("hex_x", 30.0), 8: ("octo_x", 22.5)}
SENSOR_SUITES = [
    [SensorSpec("usb", "8086:0b07")],                                                   # RealSense
    [SensorSpec("usb", "03e7:2485"), SensorSpec("fc", "gnss:ublox-m9n")],               # OAK-D + GNSS
    [SensorSpec("usb", "2b03:f880"), SensorSpec("usb", "1e4e:0100")],                   # ZED + Lepton
    [SensorSpec("ethernet", "livox:mid360"), SensorSpec("usb", "09cb:4007"),
     SensorSpec("fc", "gnss:ublox-f9p")],                                               # LiDAR + thermal + RTK
]


def random_airframe(rng: np.random.Generator, idx: int) -> tuple[TrueAirframe, dict]:
    n = int(rng.choice([4, 6, 8]))
    frame, start = FRAMES[n]
    mass = float(math.exp(rng.uniform(math.log(0.4), math.log(8.0))))
    arm = 0.12 * (mass / 0.6) ** (1 / 3) * rng.uniform(0.85, 1.15)
    ixx = mass * arm ** 2 * rng.uniform(0.18, 0.28)
    tw = rng.uniform(1.6, 5.0)
    xy, spin = ring_geometry(n, arm, start)
    af = TrueAirframe(
        name=f"rand{idx:02d}_{frame}_{mass:.2f}kg",
        frame=frame, mass=mass, inertia=np.array([ixx, ixx, 1.8 * ixx]), rotor_xy=xy, spin=spin,
        f_max=tw * mass * G / n, k_m=rng.uniform(0.010, 0.020),
        motor_tau=float(np.clip(0.02 * (mass / 0.65) ** 0.3 * rng.uniform(0.8, 1.2), 0.01, 0.08)),
        latency=rng.uniform(0.015, 0.08), drag_quad=rng.uniform(0.008, 0.025) * mass,
        sensors=list(SENSOR_SUITES[int(rng.integers(len(SENSOR_SUITES)))]),
        battery_cells=int(rng.choice([3, 4, 6])),
    )
    descriptor = {"airframe": {"name": af.name, "class": "multirotor", "geometry": frame},
                  "limits": {"max_tilt_deg": float(rng.choice([30.0, 35.0, 40.0]))}}
    return af, descriptor


def _sim_class(backend: str):
    if backend == "mujoco":
        from sar_autonomy.sim.mujoco_sim import MujocoMultirotorSim
        return MujocoMultirotorSim
    return MultirotorSim


def evaluate(args: tuple[int, int, str]) -> dict:
    idx, seed, backend = args
    rng = np.random.default_rng(seed * 1000 + idx)
    af, desc = random_airframe(rng, idx)
    if backend == "px4":
        # PX4 SITL + Gazebo: a generated model + airframe per random airframe, a fresh SITL per flight.
        # Truth = the model's mass and rotor thrust; latency, rate loop and drag are PX4 / Gazebo
        # behaviour, not model parameters, so they are identified only.
        import px4_sitl
        truth = px4_sitl.px4_random(af, idx)
        nan = float("nan")
        true_vals = {"u_true": truth.u_hover, "latency_true": nan, "tau_true": nan, "drag_true": nan}

        def make(s):
            return px4_sitl.make_fi(truth, seed=s)
    else:
        sim_cls = _sim_class(backend)
        true_vals = {"u_true": af.u_hover, "latency_true": af.latency, "tau_true": 1.96 * af.motor_tau,
                     "drag_true": af.drag_quad / af.mass}

        def make(s):
            sim = sim_cls(af, seed=s)
            return SimFlightInterface(sim, SimFirmware(af, sim), seed=s), sim
    fi, _ = make(idx)
    m = discover(fi, desc)
    out = {"name": af.name, "n": af.n_motors, "mass": af.mass, "tw": af.thrust_to_weight,
           "sensors": m.obstacle_sensor, **true_vals}
    try:
        ob = Onboarding(fi, m, desc).run()
        vm = ob.vm
        out.update(onboard_ok=ob.ok, u_hover=vm.u_hover, u_err=vm.u_hover / out["u_true"] - 1,
                   latency=vm.latency, tau=vm.tau_rate, drag=vm.drag_k, v_max=ob.v_max, warnings=ob.warnings)
        if not ob.ok:
            out.update(course_ok=False, trips=[], success=False)
            return out
        hs = gate_missions(m, vm.thrust_to_weight)["high_speed"]["allowed"]
        fi2, sim2 = make(100 + idx)
        speeds = []
        res = MissionRunner(fi2, vm, m, hs, on_cycle=lambda _s: speeds.append(float(np.linalg.norm(sim2.v[:2])))
                            ).run("common", common_rectangle())
        out.update(course_ok=res.completed, trips=[t.reason for t in res.trips], peak=res.peak_speed,
                   peak_true=max(speeds, default=float("nan")), max_err=res.max_track_err)
        pacers = [getattr(f, "pacer", None) for f in (fi, fi2)]
        if all(pacers):                          # PX4: cycles flown on a predicted state (late odometry)
            out.update(n_pred=sum(pc.n_predicted for pc in pacers), pred_ms=1e3 * max(pc.max_ahead for pc in pacers))
        out["success"] = bool(ob.ok and abs(out["u_err"]) < 0.05 and res.completed and not res.trips)
    except Exception as e:  # noqa: BLE001 - a crash is a failure to record, not to hide
        out.update(success=False, error=f"{type(e).__name__}: {e}")
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=20)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument("--backend", choices=["numpy", "mujoco", "px4"], default="numpy")
    args = ap.parse_args()
    t0 = time.time()
    jobs = [(i, args.seed, args.backend) for i in range(args.n)]
    if args.backend == "px4":                    # one PX4 + Gazebo at a time, in this process (rclpy)
        import px4_sitl
        rows = []
        for j in jobs:
            try:
                rows.append(evaluate(j))
            except Exception as e:  # noqa: BLE001 - SITL failed to start: record it, go on
                af, _ = random_airframe(np.random.default_rng(j[1] * 1000 + j[0]), j[0])
                rows.append({"name": af.name, "n": af.n_motors, "mass": af.mass, "tw": af.thrust_to_weight,
                             "sensors": "", "success": False, "error": f"{type(e).__name__}: {e}"})
            r = rows[-1]
            print(f"[{r['name']}] {'pass' if r['success'] else 'FAIL'} u_err {r.get('u_err', float('nan')):+.1%} "
                  f"v_max {r.get('v_max', float('nan')):.2f} peak {r.get('peak_true', float('nan')):.2f} "
                  f"predicted cycles {r.get('n_pred', 0)} (longest {r.get('pred_ms', 0.0):.0f} ms) "
                  f"{r.get('error', '')}{'; '.join(r.get('trips') or [])}", flush=True)
        px4_sitl.shutdown()
    else:
        with ProcessPoolExecutor(max_workers=args.workers) as ex:
            rows = list(ex.map(evaluate, jobs))
    ok = sum(r["success"] for r in rows)

    def ms(v):
        return "n/a" if math.isnan(v) else f"{v * 1000:.0f}"

    def num(v, fmt):
        return "n/a" if math.isnan(v) else format(v, fmt)
    note = []
    if args.backend == "px4":
        note = [("PX4 v1.17 SITL + Gazebo Harmonic: each airframe is a generated Gazebo model (mass, inertia, rotor "
                 "layout, rotor thrust, motor lag) with a PX4 airframe whose rate gains are PX4's x500 defaults "
                 "scaled by control authority (`scripts/px4_sitl_assets.py:rate_gains`). Airframes with GNSS fly "
                 "on PX4's GNSS + EKF2; the others on model odometry fused as external vision. Latency, rate-loop "
                 "time constant and drag are not Gazebo model parameters, so their truth is n/a."), ""]
    lines = [f"# Random-airframe stress test ({args.backend} backend)", "",
             (f"{args.n} random airframes (seed {args.seed}); same code, no tuning. "
             f"Wall time {(time.time() - t0) / 60:.1f} min."), "", *note,
             f"**Success rate: {ok}/{args.n} = {ok / args.n:.0%}** (target >= 90 %)", "",
             ("| Airframe | Motors | Mass (kg) | TW | Obstacle sensor | u_hover error | Latency id / true (ms) "
             "| tau id / true (ms) | drag id / true | v_max (m/s) | Peak speed, truth (m/s) | Course max err (m) | Result |"),
             "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for r in rows:
        if "u_err" in r:
            res = "pass" if r["success"] else ("; ".join(r.get("trips") or r.get("warnings") or [r.get("error", "fail")]))
            lines.append(
                f"| {r['name']} | {r['n']} | {r['mass']:.2f} | {r['tw']:.2f} | {r['sensors']} | {r['u_err']:+.1%} | "
                f"{ms(r['latency'])} / {ms(r['latency_true'])} | {ms(r['tau'])} / {ms(r['tau_true'])} | "
                f"{r['drag']:.4f} / {num(r['drag_true'], '.4f')} | {r['v_max']:.2f} | "
                f"{num(r.get('peak_true', float('nan')), '.2f')} | {r.get('max_err', float('nan')):.2f} | {res} |")
        else:
            lines.append(f"| {r['name']} | {r['n']} | {r['mass']:.2f} | {r['tw']:.2f} | {r['sensors']} | | | | | | | | "
                         f"{r.get('error', 'fail')} |")
    if args.backend == "px4":
        lines += ["", ("Late odometry: cycles flown on a predicted state because PX4's odometry was overdue "
                       "(`px4_bridge.CyclePacer`), with the longest prediction:"), "",
                  ", ".join(f"{r['name']} {r['n_pred']} ({r['pred_ms']:.0f} ms)" for r in rows if "n_pred" in r)]
    text = "\n".join(lines) + "\n"
    (ROOT / "results").mkdir(exist_ok=True)
    suffix = "" if args.backend == "numpy" else f"_{args.backend}"
    (ROOT / "results" / f"random_airframes{suffix}.md").write_text(text, encoding="utf-8")
    print(text)
    return 0 if ok / args.n >= 0.9 else 1


if __name__ == "__main__":
    raise SystemExit(main())
