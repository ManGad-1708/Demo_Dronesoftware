"""Phase-4 experiments on MuJoCo: SAR mission layer (BUILD_PLAN 4.1-4.6).

1. Thermal detector: precision / recall / AP on simulated frames with ground truth
2. Mock SAR scenarios: buildings with people (Drone A, indoor) and open fields with
   people and hot distractors in wind (Drone B, outdoor). Gate: >= 90 % found, zero collisions
3. Monitors, each injected: low battery, datalink loss, estimator fault, operator commands
4. Ground-station replay pages (results/gcs_*.html)

Writes results/sar_report.md. Ground truth is used only for scoring.

    python experiments/sar_scenarios.py [--buildings 5] [--fields 4] [--workers 7]
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sar_autonomy.discovery import discover, load_descriptor
from sar_autonomy.flight_interface_mujoco import MujocoFlightInterface
from sar_autonomy.gcs import GroundStation, OperatorCommand
from sar_autonomy.onboarding import Onboarding
from sar_autonomy.perception_sar import ThermalPersonDetector
from sar_autonomy.sar_mission import SarConfig, SarMission
from sar_autonomy.sim import drone_a, drone_b
from sar_autonomy.sim.mujoco_sensors import Mount, ThermalCameraSim
from sar_autonomy.sim.mujoco_sim import MujocoMultirotorSim
from sar_autonomy.sim.worlds import building, open_field
from sar_autonomy.vehicle_model import VehicleModel

RESULTS = ROOT / "results"
FOUND_RADIUS = 2.0       # m: a confirmed victim within this of a true person counts as found (task 4.2)


def model_for(af, desc) -> VehicleModel:
    path = RESULTS / f"vehicle_model_{af.name}_mujoco.yaml"
    if path.exists():
        return VehicleModel.load(path)
    fi = MujocoFlightInterface(af, descriptor=desc, sensors=False)
    ob = Onboarding(fi, discover(fi, desc), desc).run()
    ob.vm.save(path)
    return ob.vm


def score(confirmed, victims):
    found, errs = 0, []
    for v in victims:
        d = [np.linalg.norm(np.array(c["p"][:2]) - v[:2]) for c in confirmed]
        if d and min(d) < FOUND_RADIUS:
            found += 1
            errs.append(min(d))
    fp = sum(1 for c in confirmed if min(np.linalg.norm(np.array(c["p"][:2]) - v[:2]) for v in victims) >= FOUND_RADIUS)
    return found, fp, errs


# --------------------------------------------------------------------------- missions
def run_mission(args) -> dict:
    kind, seed, inject, export = args
    if kind == "indoor":
        af, desc = drone_a(), load_descriptor(ROOT / "airframes" / "drone_a.yaml")
        sc = building(seed)
        cfg = SarConfig("indoor", sc.bounds, tuple(sc.start[:2]), 1.2, time_budget=600, entry=(3.0, 1.5))
        kw = {}
    else:
        af, desc = drone_b(), load_descriptor(ROOT / "airframes" / "drone_b.yaml")
        sc = open_field(seed)
        cfg = SarConfig("outdoor", sc.bounds, tuple(sc.start[:2]), 30.0, time_budget=900, map_res=1.0)
        kw = {"wind": (3.0, 1.0, 0.0), "gust_std": 0.8}
    if inject == "battery":
        kw["battery_frac"] = 0.45
    vm = model_for(af, desc)
    fi = MujocoFlightInterface(af, world=sc.world, descriptor=desc, p0=tuple(sc.start),
                               indoor_regions=sc.indoor_regions, seed=seed, **kw)
    m = discover(fi, desc)
    vm = vm.copy(d_sense=m.d_sense_m, perception_latency=m.perception_latency_s)
    gcs = GroundStation()
    if inject == "link":
        fi.link_schedule = lambda t: not (50.0 < t < 150.0)          # 100 s outage
    elif inject == "fault":
        fi.health_schedule = lambda t: not (70.0 < t < 72.0)         # estimator failure
    elif inject == "operator":
        for c in (OperatorCommand("pause", t_issue=45.0), OperatorCommand("resume", t_issue=55.0),
                  OperatorCommand("goto", (60.0, 30.0), t_issue=70.0), OperatorCommand("rtl", t_issue=120.0)):
            gcs.command(c)
    t = time.time()
    mis = SarMission(fi, m, vm, desc, cfg, gcs)
    res = mis.run()
    found, fp, errs = score(res.confirmed, sc.victims)
    home_err = float(np.linalg.norm(fi.sim.p[:2] - np.array(cfg.home)))
    if export:
        occ = mis.occupancy_export() if kind == "indoor" else None
        gcs.export_html(RESULTS / f"gcs_{kind}.html", f"{kind.capitalize()} SAR replay ({sc.name})", occ,
                        [v[:2].tolist() for v in sc.victims], sc.bounds)
    return {"kind": kind, "seed": seed, "inject": inject, "outcome": res.outcome, "found": found,
            "victims": len(sc.victims), "fp": fp, "err_mean": float(np.mean(errs)) if errs else math.nan,
            "collisions": len(fi.collisions()), "trips": res.trips, "duration": res.duration_s,
            "coverage": res.coverage, "battery_end": fi.battery()["remaining"], "home_err": home_err,
            "landed": bool(fi.sim.on_ground), "events": res.events, "wall": time.time() - t}


# --------------------------------------------------------------------------- detector evaluation
def eval_thermal(n_frames: int = 300, seed: int = 0) -> dict:
    rng = np.random.default_rng(seed)
    det = ThermalPersonDetector()
    rows = []                                    # (confidence, is_true_positive)
    n_gt = 0
    for k in range(n_frames):
        sc = open_field(int(rng.integers(0, 50)))
        x, y = rng.uniform(0, 120), rng.uniform(0, 60)
        h = rng.uniform(20, 40)
        sim = MujocoMultirotorSim(drone_b(), world=sc.world, p0=(x, y, h), yaw0=rng.uniform(-math.pi, math.pi),
                                  airborne=True)
        mount = Mount.from_list([0.1, 0, -0.08, 0, math.pi / 2, 0])
        cam = ThermalCameraSim(sim, mount, latency=0.0, seed=k)
        img = cam._capture()
        R = sim.R
        o = sim.data.xpos[sim.body_id] + R @ mount.pos
        Rw = R @ mount.R
        rows_px, cols_px = img.temps.shape
        fx = (cols_px / 2) / math.tan(math.radians(img.hfov_deg) / 2)
        fy = (rows_px / 2) / math.tan(math.radians(img.vfov_deg) / 2)
        gts = []
        for i, v in enumerate(sc.victims):
            P = v + np.array([0, 0, 0.16])
            d = Rw.T @ (P - o)
            if d[0] <= 0:
                continue
            u, w = cols_px / 2 - fx * d[1] / d[0], rows_px / 2 - fy * d[2] / d[0]
            if not (0 <= u < cols_px and 0 <= w < rows_px):
                continue
            g = np.zeros(1, np.int32)
            dist = mujoco.mj_ray(sim.model, sim.data, o, (P - o) / np.linalg.norm(P - o), None, 1, sim.body_id, g)
            name = mujoco.mj_id2name(sim.model, mujoco.mjtObj.mjOBJ_GEOM, int(g[0])) or ""
            if dist > 0 and name.startswith(f"victim{i}"):                # not hidden under a tree
                gts.append((u, w))
        n_gt += len(gts)
        used = set()
        for dd in sorted(det.detect(img, h), key=lambda q: -q.confidence):
            c0, r0, c1, r1 = dd.bbox
            hit = next((j for j, (u, w) in enumerate(gts) if j not in used
                        and c0 - 2 <= u <= c1 + 2 and r0 - 2 <= w <= r1 + 2), None)
            if hit is not None:
                used.add(hit)
            rows.append((dd.confidence, hit is not None))
    rows.sort(key=lambda r: -r[0])
    tp = np.cumsum([r[1] for r in rows])
    fp = np.cumsum([not r[1] for r in rows])
    prec = tp / np.maximum(tp + fp, 1)
    rec = tp / max(n_gt, 1)
    ap = 0.0
    for thr in np.linspace(0, 1, 11):                                   # 11-point interpolated AP
        p = prec[rec >= thr]
        ap += (p.max() if len(p) else 0.0) / 11
    return {"frames": n_frames, "people_in_view": n_gt, "detections": len(rows),
            "precision": float(prec[-1]) if len(prec) else math.nan,
            "recall": float(rec[-1]) if len(rec) else math.nan, "ap": ap}


# --------------------------------------------------------------------------- report
def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--buildings", type=int, default=5)
    ap.add_argument("--fields", type=int, default=4)
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    args = ap.parse_args()
    RESULTS.mkdir(exist_ok=True)
    t0 = time.time()
    model_for(drone_a(), load_descriptor(ROOT / "airframes" / "drone_a.yaml"))
    model_for(drone_b(), load_descriptor(ROOT / "airframes" / "drone_b.yaml"))
    jobs = ([("indoor", s, None, s == 0) for s in range(args.buildings)]
            + [("outdoor", s, None, s == 0) for s in range(args.fields)]
            + [("outdoor", 1, "battery", False), ("outdoor", 2, "link", False),
               ("outdoor", 3, "fault", False), ("outdoor", 0, "operator", False)])
    with ProcessPoolExecutor(max_workers=args.workers) as ex:
        fut = ex.submit(eval_thermal, 300)
        runs = list(ex.map(run_mission, jobs))
        thermal = fut.result()
    scen = [r for r in runs if r["inject"] is None]
    inj = {r["inject"]: r for r in runs if r["inject"]}
    found = sum(r["found"] for r in scen)
    total = sum(r["victims"] for r in scen)
    coll = sum(r["collisions"] for r in runs)

    def ev(r, kind):
        return [e for e in r["events"] if e["kind"] == kind or kind in e["text"]]

    checks = {
        "battery": bool([e for e in inj["battery"]["events"] if e["kind"] == "monitor" and "battery" in e["text"]])
        and inj["battery"]["home_err"] < 3.0 and inj["battery"]["landed"],
        "link": any("returning to regain" in e["text"] for e in inj["link"]["events"])
        and any(e["text"] == "datalink restored" for e in inj["link"]["events"])
        and any("resuming search" in e["text"] for e in inj["link"]["events"]) and inj["link"]["landed"],
        "fault": inj["fault"]["outcome"] == "landed after fault" and inj["fault"]["landed"],
        "operator": all(any(k in e["text"] for e in inj["operator"]["events"]) for k in ("paused", "go-to", "return"))
        and inj["operator"]["home_err"] < 3.0,
    }
    lines = ["# Phase-4 report: search-and-rescue mission layer (MuJoCo)", "",
             (f"Wall time {(time.time() - t0) / 60:.1f} min. Same mission code for both drones; the mission "
             "type and sensors come from the Capability Manifest."), "", "## Gate", "",
             "| Criterion | Result |", "| --- | --- |",
             (f"| 4.6 Finds >= 90 % of targets, zero collisions | {'PASS' if found / total >= 0.9 and coll == 0 else 'FAIL'} "
             f"({found}/{total} = {found / total:.0%} found, {coll} collisions in all {len(runs)} missions) |"),
             (f"| 4.2 Position error < 2 m | {'PASS' if all(np.nanmax([r['err_mean']]) < 2 for r in scen) else 'FAIL'} "
             f"(mean {np.nanmean([r['err_mean'] for r in scen]):.2f} m) |")]
    for k, label in (("battery", "Battery return-to-home"), ("link", "Datalink loss: continue, then return to regain"),
                     ("fault", "Estimator fault: hold, land, report"), ("operator", "Operator pause / resume / go-to / RTL")):
        lines.append(f"| 4.4 {label} | {'PASS' if checks[k] else 'FAIL'} |")
    lines.append(f"| 4.1 Thermal detector on simulated frames | precision {thermal['precision']:.2f}, recall "
                 f"{thermal['recall']:.2f}, AP {thermal['ap']:.2f} |")
    lines += ["", "## Mock SAR scenarios", "",
              ("| Scenario | Drone | Found | False positives | Mean position error (m) | Collisions | RA trips | "
              "Search coverage | Mission time (s) | Battery left | Landed at home |"),
              "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for r in scen:
        name = f"building {r['seed']}" if r["kind"] == "indoor" else f"open field {r['seed']} (3 m/s wind)"
        lines.append(f"| {name} | {'A' if r['kind'] == 'indoor' else 'B'} | {r['found']}/{r['victims']} | {r['fp']} | "
                     f"{r['err_mean']:.2f} | {r['collisions']} | {len(r['trips'])} | {r['coverage']:.0%} | "
                     f"{r['duration']:.0f} | {r['battery_end']:.0%} | {'yes' if r['home_err'] < 3 and r['landed'] else 'no'} |")
    lines += ["", ("The open fields each contain 3 hot non-human objects (38-50 deg C, car-sized); "
              "none was reported as a victim unless listed under false positives."), "",
              "## Injected faults and operator commands (Drone B, open field)", ""]
    for k in ("battery", "link", "fault", "operator"):
        r = inj[k]
        lines += [f"### {k}: {'PASS' if checks[k] else 'FAIL'}", "",
                  (f"Outcome: {r['outcome']}; found {r['found']}/{r['victims']}; collisions {r['collisions']}; "
                  f"landed {r['home_err']:.1f} m from home; battery left {r['battery_end']:.0%}."), ""]
        lines += ["| t (s) | Event |", "| --- | --- |"]
        lines += [f"| {e['t']} | {e['text']} |" for e in r["events"]]
        lines.append("")
    lines += ["## Thermal detector (classical, on simulated LWIR frames)", "",
              (f"{thermal['frames']} frames from random poses at 20-40 m over random fields; "
              f"{thermal['people_in_view']} unoccluded people in view; {thermal['detections']} detections. "
              f"Precision {thermal['precision']:.2f}, recall {thermal['recall']:.2f}, 11-point AP {thermal['ap']:.2f}. "
              "A detection counts when it covers a true person's projected position (+/- 2 px)."), "",
              "Replays: [indoor](gcs_indoor.html), [outdoor](gcs_outdoor.html).", ""]
    (RESULTS / "sar_report.md").write_text("\n".join(lines), encoding="utf-8")
    print("\n".join(lines[:14]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
