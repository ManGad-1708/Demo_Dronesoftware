"""Export flight data for the showcase website (docs/).

Flies obstacle course 0 on MuJoCo with Drone A (depth camera, no prior map) in clear
air and in fog, and writes the true obstacles, the map the drone built, the flown path
and the live speed limit to docs/data/flights.js (a script rather than JSON, so the page
also works opened straight from disk). Same code path as experiments/phase3_navigation.py;
ground truth is exported only for drawing.

    python experiments/export_site_data.py
"""
from __future__ import annotations

import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))

from phase3_navigation import identified_model, setup

from sar_autonomy.sim import drone_a
from sar_autonomy.sim.worlds import obstacle_course
from sar_autonomy.vehicle_model import VehicleModel

OUT = ROOT / "docs" / "data" / "flights.js"


def box_corners(b) -> list[list[float]]:
    c, s = math.cos(b.yaw), math.sin(b.yaw)
    hx, hy = b.size[0], b.size[1]
    return [[round(b.pos[0] + c * x - s * y, 3), round(b.pos[1] + s * x + c * y, 3)]
            for x, y in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))]


def fly(args) -> dict:
    seed, visibility, vm_dict = args
    sc = obstacle_course(seed)
    fi, pl, nav, _ = setup(drone_a(), sc, VehicleModel(**vm_dict), visibility, seed)
    nav.takeoff()
    st = nav.goto(sc.goal[:2], max_replans=40)
    L = pl.log.arrays()
    k = slice(None, None, 10)                                   # 10 Hz is plenty for drawing
    g = nav.grid
    cells = np.zeros((g.nx, g.ny), np.int8)
    cells[g.free] = 1
    cells[g.occupied] = 2
    vl = np.array(nav.stats.v_limit_log)
    return {
        "visibility": None if math.isinf(visibility) else visibility,
        "result": st.result, "collisions": len(fi.collisions()), "replans": nav.stats.replans,
        "t": np.round(L["t"][k], 2).tolist(),
        "path": np.round(L["p"][k, :2], 2).tolist(),
        "speed": np.round(np.linalg.norm(L["v"][k, :2], axis=1), 2).tolist(),
        "vlim": [[round(a, 2), round(b, 2), None if math.isnan(c) else round(c, 2)] for a, b, c in vl[::5]],
        "grid": {"x0": g.x0, "y0": g.y0, "res": g.res, "nx": g.nx, "ny": g.ny,
                 "cells": "".join(map(str, cells.ravel()))},
        "obstacles": [box_corners(b) for b in sc.world.boxes if b.pos[2] - b.size[2] < 2.0],
        "start": np.round(sc.start[:2], 2).tolist(), "goal": np.round(sc.goal[:2], 2).tolist(),
    }


def main() -> int:
    vm = identified_model()
    jobs = [(0, math.inf, vm.__dict__), (0, 8.0, vm.__dict__), (0, 5.0, vm.__dict__)]
    with ProcessPoolExecutor(3) as ex:
        runs = list(ex.map(fly, jobs))
    OUT.parent.mkdir(parents=True, exist_ok=True)
    data = json.dumps({"course": 0, "drone": "A (small quad, depth camera)", "runs": runs}, separators=(",", ":"))
    OUT.write_text(f"window.FLIGHTS = {data};\n", encoding="utf-8")
    for r in runs:
        print(r["visibility"], r["result"], "collisions", r["collisions"], "peak", max(r["speed"]))
    print("wrote", OUT, f"{OUT.stat().st_size / 1e3:.0f} kB")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
