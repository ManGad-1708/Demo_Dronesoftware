"""Random-airframe stress test (BUILD_PLAN task 1.9).

N random quads, hexes and octos with randomised mass, arm length, motor
constants, motor lag, latency, drag and sensor suite (thrust-to-weight in
[1.6, 5]). Each one gets the same code: discover -> onboard -> fly the common
course. Success = onboarding accepted, u_hover within 5 % of truth, and the
course flown with zero runtime-assurance trips.

    python experiments/random_airframes.py [--n 20] [--seed 0] [--workers 7] [--backend numpy|mujoco]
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

from sar_autonomy.discovery import discover, gate_missions  # noqa: E402
from sar_autonomy.flight_interface import SimFlightInterface  # noqa: E402
from sar_autonomy.missions import MissionRunner, common_rectangle  # noqa: E402
from sar_autonomy.onboarding import Onboarding  # noqa: E402
from sar_autonomy.sim import G, MultirotorSim, SensorSpec, SimFirmware, TrueAirframe, ring_geometry  # noqa: E402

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
    sim_cls = _sim_class(backend)
    rng = np.random.default_rng(seed * 1000 + idx)
    af, desc = random_airframe(rng, idx)
    sim = sim_cls(af, seed=idx)
    fi = SimFlightInterface(sim, SimFirmware(af, sim), seed=idx)
    m = discover(fi, desc)
    out = {"name": af.name, "n": af.n_motors, "mass": af.mass, "tw": af.thrust_to_weight,
           "latency_true": af.latency, "u_true": af.u_hover, "sensors": m.obstacle_sensor}
    try:
        ob = Onboarding(fi, m, desc).run()
        vm = ob.vm
        out.update(onboard_ok=ob.ok, u_hover=vm.u_hover, u_err=vm.u_hover / af.u_hover - 1,
                   latency=vm.latency, tau=vm.tau_rate, tau_true=1.96 * af.motor_tau,
                   drag=vm.drag_k, drag_true=af.drag_quad / af.mass, v_max=ob.v_max, warnings=ob.warnings)
        if not ob.ok:
            out.update(course_ok=False, trips=[], success=False)
            return out
        hs = gate_missions(m, vm.thrust_to_weight)["high_speed"]["allowed"]
        sim2 = sim_cls(af, seed=100 + idx)
        fi2 = SimFlightInterface(sim2, SimFirmware(af, sim2), seed=100 + idx)
        res = MissionRunner(fi2, vm, m, hs).run("common", common_rectangle())
        out.update(course_ok=res.completed, trips=[t.reason for t in res.trips], peak=res.peak_speed,
                   max_err=res.max_track_err)
        out["success"] = bool(ob.ok and abs(out["u_err"]) < 0.05 and res.completed and not res.trips)
    except Exception as e:  # noqa: BLE001 - a crash is a failure to record, not to hide
        out.update(success=False, error=f"{type(e).__name__}: {e}")
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=20)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument("--backend", choices=["numpy", "mujoco"], default="numpy")
    args = ap.parse_args()
    t0 = time.time()
    with ProcessPoolExecutor(max_workers=args.workers) as ex:
        rows = list(ex.map(evaluate, [(i, args.seed, args.backend) for i in range(args.n)]))
    ok = sum(r["success"] for r in rows)
    lines = [f"# Random-airframe stress test ({args.backend} backend)", "",
             f"{args.n} random airframes (seed {args.seed}); same code, no tuning. "
             f"Wall time {(time.time() - t0) / 60:.1f} min.", "",
             f"**Success rate: {ok}/{args.n} = {ok / args.n:.0%}** (target >= 90 %)", "",
             "| Airframe | Motors | Mass (kg) | TW | Obstacle sensor | u_hover error | Latency id / true (ms) "
             "| tau id / true (ms) | drag id / true | v_max (m/s) | Course max err (m) | Result |",
             "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for r in rows:
        if "u_err" in r:
            res = "pass" if r["success"] else ("; ".join(r.get("trips") or r.get("warnings") or ["fail"]))
            lines.append(
                f"| {r['name']} | {r['n']} | {r['mass']:.2f} | {r['tw']:.2f} | {r['sensors']} | {r['u_err']:+.1%} | "
                f"{r['latency'] * 1000:.0f} / {r['latency_true'] * 1000:.0f} | {r['tau'] * 1000:.0f} / {r['tau_true'] * 1000:.0f} | "
                f"{r['drag']:.4f} / {r['drag_true']:.4f} | {r['v_max']:.2f} | {r.get('max_err', float('nan')):.2f} | {res} |")
        else:
            lines.append(f"| {r['name']} | {r['n']} | {r['mass']:.2f} | {r['tw']:.2f} | {r['sensors']} | | | | | | | "
                         f"{r.get('error', 'fail')} |")
    text = "\n".join(lines) + "\n"
    (ROOT / "results").mkdir(exist_ok=True)
    suffix = "" if args.backend == "numpy" else f"_{args.backend}"
    (ROOT / "results" / f"random_airframes{suffix}.md").write_text(text, encoding="utf-8")
    print(text)
    return 0 if ok / args.n >= 0.9 else 1


if __name__ == "__main__":
    raise SystemExit(main())
