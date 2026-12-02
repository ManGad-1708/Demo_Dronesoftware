"""Drone B onboarding alone on PX4 SITL (tuning aid): prints the identification and envelope ramp.

    PYTHONPATH=$PWD python3 experiments/px4_diag_b.py [PARAM=VALUE ...]

PARAM=VALUE pairs are set with px4-param before arming (runtime overrides for trying gains).
"""
from __future__ import annotations

import subprocess
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))

import px4_sitl

from sar_autonomy.discovery import discover, load_descriptor
from sar_autonomy.onboarding import Onboarding


def main() -> None:
    af = px4_sitl.px4_drone_b()
    fi, truth = px4_sitl.make_fi(af)
    for kv in sys.argv[1:]:
        k, v = kv.split("=")
        subprocess.run(["./bin/px4-param", "set", k, v], cwd=px4_sitl.BUILD, check=True,
                       stdout=subprocess.DEVNULL)
        print("set", k, v)
    m = discover(fi, load_descriptor(ROOT / "airframes" / "drone_b.yaml"))
    ob = Onboarding(fi, m, load_descriptor(ROOT / "airframes" / "drone_b.yaml"))
    P, V = [], []
    ob.pilot.on_cycle = lambda _s: (P.append(truth.p.copy()), V.append(truth.v.copy()))
    t = time.time()
    res = ob.run()
    print(f"wall {time.time() - t:.0f} s ok={res.ok} warnings={res.warnings}")
    vm = res.vm
    print(f"u_hover {vm.u_hover:.4f} (truth {af.u_hover:.4f}) pulse {res.u_hover_pulse:.4f} "
          f"latency {vm.latency * 1e3:.1f} ms tau {vm.tau_rate * 1e3:.1f} ms drag {vm.drag_k:.4f} v_max {res.v_max:.2f}")
    for r in res.envelope:
        print("  envelope", {k: round(v, 3) if isinstance(v, float) else v for k, v in r.items()})
    L = ob.pilot.log.arrays()
    n = min(len(P), len(L["t"]))
    p, pr, pe = np.array(P[:n]), L["p_ref"][:n], L["p"][:n]
    p = p - p[0] + pe[0]
    for tag in sorted({t for t in L["tag"] if t.startswith("envelope")}):
        msk = np.array([t == tag for t in L["tag"][:n]])
        e_est = np.linalg.norm(pe[msk] - pr[msk], axis=1)
        e_true = np.linalg.norm(p[msk] - pr[msk], axis=1)
        sp = np.linalg.norm(np.array(V[:n])[msk][:, :2], axis=1)
        print(f"  {tag}: est-err max {e_est.max():.3f}  truth-err max {e_true.max():.3f}  "
              f"est-vs-truth max {np.linalg.norm(pe[msk] - p[msk], axis=1).max():.3f}  peak truth speed {sp.max():.2f}")
    px4_sitl.shutdown()


if __name__ == "__main__":
    main()
