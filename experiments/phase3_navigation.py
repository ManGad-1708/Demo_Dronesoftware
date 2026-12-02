"""Phase-3 experiments on MuJoCo (BUILD_PLAN 3.2-3.7), Drone A with its depth camera.

1. Obstacle courses: 20 random courses, no prior map, governor speed -> zero collisions?
2. Fog: the same course with visibility inf / 4 m / 2.5 m -> v_max must drop
3. Exploration: frontier exploration of three buildings -> fraction of the floor mapped
4. Indoor/outdoor handover: fly out-in-out through a doorway, odometry + GNSS fusion

Writes results/phase3_report.md. Ground truth is used only for scoring.

    python experiments/phase3_navigation.py [--courses 20] [--workers 7]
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

from sar_autonomy.discovery import discover, gate_missions, load_descriptor
from sar_autonomy.estimation import HandoverEstimator
from sar_autonomy.flight_interface_mujoco import MujocoFlightInterface
from sar_autonomy.governor import speed_limit
from sar_autonomy.mapping import OccupancyGrid2D
from sar_autonomy.navigation import Navigator
from sar_autonomy.onboarding import Onboarding
from sar_autonomy.pilot import Pilot
from sar_autonomy.planning import vehicle_radius
from sar_autonomy.sim import SensorSpec, drone_a
from sar_autonomy.sim.worlds import building, obstacle_course
from sar_autonomy.vehicle_model import VehicleModel

RESULTS = ROOT / "results"
DESC = load_descriptor(ROOT / "airframes" / "drone_a.yaml")


def identified_model() -> VehicleModel:
    path = RESULTS / "vehicle_model_drone_a_small_quad_mujoco.yaml"
    if path.exists():
        return VehicleModel.load(path)
    af = drone_a()
    fi = MujocoFlightInterface(af, descriptor=DESC, sensors=False)
    ob = Onboarding(fi, discover(fi, DESC), DESC).run()
    ob.vm.save(path)
    return ob.vm


def min_clearance(p: np.ndarray, world) -> float:
    """True 3-D distance from the flown path (airborne part) to the nearest obstacle surface
    (furniture the drone legitimately flies over counts by its vertical clearance)."""
    q = p[p[:, 2] > 0.3]
    best = math.inf
    for b in world.boxes:
        c, s = math.cos(-b.yaw), math.sin(-b.yaw)
        d = q[:, :2] - np.array(b.pos[:2])
        lx, ly = c * d[:, 0] - s * d[:, 1], s * d[:, 0] + c * d[:, 1]
        dx, dy = np.maximum(np.abs(lx) - b.size[0], 0), np.maximum(np.abs(ly) - b.size[1], 0)
        dz = np.maximum(np.abs(q[:, 2] - b.pos[2]) - b.size[2], 0)
        best = min(best, float(np.sqrt(dx * dx + dy * dy + dz * dz).min()))
    return best


def setup(af, sc, vm, visibility=math.inf, seed=0, bounds_pad=2.0, region=False):
    fi = MujocoFlightInterface(af, world=sc.world, descriptor=DESC, p0=tuple(sc.start),
                               indoor_regions=sc.indoor_regions, visibility=visibility, seed=seed)
    m = discover(fi, DESC)
    vm = vm.copy(d_sense=m.d_sense_m, perception_latency=m.perception_latency_s)
    hs = gate_missions(m, vm.thrust_to_weight)["high_speed"]["allowed"]
    x0, y0, x1, y1 = sc.bounds
    hx, hy = sc.start[:2]
    grid = OccupancyGrid2D((min(x0, hx) - bounds_pad - 4, min(y0, hy) - bounds_pad - 4,
                            max(x1, hx) + bounds_pad, max(y1, hy) + bounds_pad), res=0.2)
    mask = None
    if region:
        ii, jj = np.meshgrid(np.arange(grid.nx), np.arange(grid.ny), indexing="ij")
        cx, cy = grid.x0 + (ii + 0.5) * grid.res, grid.y0 + (jj + 0.5) * grid.res
        mask = (cx > x0) & (cx < x1) & (cy > y0) & (cy < y1)
    pl = Pilot(fi, vm, v_max=speed_limit(vm, hs).v_max)
    pl.limit_speed = True
    radius = vehicle_radius(DESC)
    nav = Navigator(fi, pl, m, vm, hs, grid, radius + 0.3, 1.5 if not region else 1.2, mask,
                    r_tight=radius + 0.22)
    return fi, pl, nav, mask


def run_course(args):
    seed, visibility, vm_dict = args
    af = drone_a()
    vm = VehicleModel(**vm_dict)
    sc = obstacle_course(seed)
    fi, pl, nav, _ = setup(af, sc, vm, visibility, seed)
    t = time.time()
    nav.takeoff()
    st = nav.goto(sc.goal[:2], max_replans=40)
    L = pl.log.arrays()
    p = L["p"]
    vl = np.array(nav.stats.v_limit_log)
    return {"seed": seed, "visibility": visibility, "result": st.result, "collisions": len(fi.collisions()),
            "trips": len(pl.ra.history), "time": float(pl.state.t), "replans": nav.stats.replans,
            "peak": float(np.linalg.norm(L["v"][:, :2], axis=1).max()),
            "vlim_median": float(np.median(vl[:, 1])), "dsense_median": float(np.nanmedian(vl[:, 2])),
            "clearance": min_clearance(p, sc.world), "wall": time.time() - t,
            "end_err": float(np.linalg.norm(pl.state.p[:2] - sc.goal[:2]))}


def run_explore(args):
    seed, vm_dict = args
    af = drone_a()
    vm = VehicleModel(**vm_dict)
    sc = building(seed)
    fi, pl, nav, mask = setup(af, sc, vm, seed=seed, region=True)
    nav.takeoff(1.2)
    nav.look_around()
    nav.goto([3.0, 1.5])
    res = nav.explore(time_budget=400)
    known = ~nav.grid.unknown
    return {"seed": seed, "result": res["result"], "known": float(known[mask].mean()),
            "collisions": len(fi.collisions()), "trips": len(pl.ra.history), "time": float(pl.state.t),
            "replans": nav.stats.replans, "clearance": min_clearance(pl.log.arrays()["p"], sc.world)}


def run_handover(vm: VehicleModel) -> dict:
    """Out of the building, in through the door, around the lobby, back out."""
    af = drone_a()
    af.sensors = list(af.sensors) + [SensorSpec("fc", "gnss:ublox-m9n")]   # this variant carries GNSS
    sc = building(0)
    fi, _pl, nav, _ = setup(af, sc, vm, seed=3)
    est = HandoverEstimator()
    rows = []

    def hook(frames, s):
        for od in frames.get("odom", []):
            fs = est.update_odom(od)
            rows.append((od.t, *fs.p, *fi.sim.p, fs.gnss_used))
        for fx in frames.get("gnss", []):
            est.update_gnss(fx)

    nav.frame_hooks.append(hook)
    nav.takeoff(1.2)
    nav.look_around()
    for wp in ([3.0, 1.5], [6.0, 5.0], [3.0, 2.0], [3.0, -5.0], [8.0, -6.0]):
        nav.goto(wp)
    a = np.array(rows, float)
    t, pe, pt, used = a[:, 0], a[:, 1:4], a[:, 4:7], a[:, 7].astype(bool)
    step_est = np.linalg.norm(np.diff(pe[:, :2], axis=0), axis=1)
    step_true = np.linalg.norm(np.diff(pt[:, :2], axis=0), axis=1)
    flying = pt[1:, 2] > 0.3                 # in flight only: the one-off anchoring to GNSS happens on the ground
    step_est, step_true = step_est[flying], step_true[flying]
    err = np.linalg.norm(pe[:, :2] - pt[:, :2], axis=1)
    inside = np.array([sc.indoor_regions[0][0] <= q[0] <= sc.indoor_regions[0][2]
                       and sc.indoor_regions[0][1] <= q[1] <= sc.indoor_regions[0][3] for q in pt])
    return {"max_extra_step": float(np.max(step_est - step_true)), "err_out": float(np.median(err[~inside])),
            "err_in_max": float(err[inside].max()) if inside.any() else math.nan,
            "gnss_used_inside": float(used[inside].mean()) if inside.any() else math.nan,
            "samples": len(t), "collisions": len(fi.collisions())}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--courses", type=int, default=20)
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    args = ap.parse_args()
    RESULTS.mkdir(exist_ok=True)
    t0 = time.time()
    vm = identified_model()
    vmd = {k: v for k, v in vm.to_dict(derived=False).items()}
    with ProcessPoolExecutor(max_workers=args.workers) as ex:
        courses = list(ex.map(run_course, [(s, math.inf, vmd) for s in range(args.courses)]))
        fog = list(ex.map(run_course, [(0, v, vmd) for v in (math.inf, 8.0, 5.0)]))
        expl = list(ex.map(run_explore, [(s, vmd) for s in range(3)]))
    hand = run_handover(vm)

    ok = [c for c in courses if c["result"] == "arrived" and c["collisions"] == 0 and c["trips"] == 0]
    total_coll = sum(c["collisions"] for c in courses)
    lines = ["# Phase-3 report: perception, mapping and planning (MuJoCo, Drone A)", "",
             (f"Wall time {(time.time() - t0) / 60:.1f} min. Drone A uses its identified Vehicle Model; "
             "depth camera only, no prior map."), "", "## Gate", "", "| Criterion | Result |", "| --- | --- |",
             (f"| 3.6 Obstacle courses at governor speed, zero collisions over {args.courses} runs | "
             f"{'PASS' if total_coll == 0 and len(ok) == len(courses) else 'FAIL'} ({len(ok)}/{len(courses)} reached the goal "
             f"cleanly, {total_coll} collisions) |"),
             f"| 3.5 v_max drops in fog | {'PASS' if fog[2]['vlim_median'] < fog[1]['vlim_median'] < fog[0]['vlim_median'] else 'FAIL'} |",
             (f"| 3.7 Explores the test building | {'PASS' if min(e['known'] for e in expl) > 0.9 else 'FAIL'} "
             f"(mapped {', '.join(format(e['known'], '.0%') for e in expl)} of the floor) |"),
             (f"| 3.3 Doorway handover without a jump | {'PASS' if hand['max_extra_step'] < 0.1 else 'FAIL'} "
             f"(largest extra step {hand['max_extra_step'] * 100:.1f} cm) |"), "",
             "## 1. Obstacle courses", "",
             "| Seed | Result | Collisions | RA trips | Flight time (s) | Replans | Peak speed (m/s) | Median live v_max (m/s) | Min true clearance (m) |",
             "| --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for c in courses:
        lines.append(f"| {c['seed']} | {c['result']} | {c['collisions']} | {c['trips']} | {c['time']:.1f} | {c['replans']} | "
                     f"{c['peak']:.2f} | {c['vlim_median']:.2f} | {c['clearance']:.2f} |")
    lines += ["", ("Clearance is measured from the drone's centre to the nearest obstacle surface; the drone's "
              f"own radius is {vehicle_radius(DESC):.2f} m."), "",
              "## 2. Fog (course 0)", "",
              "| Visibility | Median live d_sense (m) | Median live v_max (m/s) | Peak speed (m/s) | Flight time (s) | Collisions |",
              "| --- | --- | --- | --- | --- | --- |"]
    for f in fog:
        vis = "clear" if math.isinf(f["visibility"]) else f"{f['visibility']:.1f} m"
        lines.append(f"| {vis} | {f['dsense_median']:.2f} | {f['vlim_median']:.2f} | {f['peak']:.2f} | {f['time']:.1f} | {f['collisions']} |")
    lines += ["", "## 3. Frontier exploration of the building (400 s budget)", "",
              "| Building seed | Floor mapped | Ended because | Collisions | RA trips | Replans | Min true clearance (m) |",
              "| --- | --- | --- | --- | --- | --- | --- |"]
    for e in expl:
        lines.append(f"| {e['seed']} | {e['known']:.1%} | {e['result']} | {e['collisions']} | {e['trips']} | "
                     f"{e['replans']} | {e['clearance']:.2f} |")
    lines += ["", "## 4. Indoor/outdoor handover (odometry with 1 % drift + GNSS, lost indoors)", "",
              "| Metric | Value |", "| --- | --- |",
              f"| Largest estimate step beyond the true motion | {hand['max_extra_step'] * 100:.1f} cm |",
              f"| Median error outdoors | {hand['err_out']:.2f} m |",
              f"| Largest error indoors (odometry only) | {hand['err_in_max']:.2f} m |",
              f"| GNSS used while indoors | {hand['gnss_used_inside']:.0%} |", ""]
    (RESULTS / "phase3_report.md").write_text("\n".join(lines), encoding="utf-8")
    print("\n".join(lines[:12]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
