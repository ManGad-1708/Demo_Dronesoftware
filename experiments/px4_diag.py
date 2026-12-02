"""One onboarding flight alone on PX4 SITL (tuning aid): prints the identification and envelope ramp.

    PYTHONPATH=$PWD python3 experiments/px4_diag.py [b | rand:IDX] [PARAM=VALUE ...]

`b` is the trial's drone B (default); `rand:IDX` is random_airframes.py's airframe IDX (seed 0).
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
    args = sys.argv[1:]
    which = args.pop(0) if args and "=" not in args[0] else "b"
    if which.startswith("rand:"):
        import random_airframes
        idx = int(which.split(":")[1])
        raf, desc = random_airframes.random_airframe(np.random.default_rng(idx), idx)
        af = px4_sitl.px4_random(raf, idx)
    else:
        af, desc = px4_sitl.px4_drone_b(), load_descriptor(ROOT / "airframes" / "drone_b.yaml")
    fi, truth = px4_sitl.make_fi(af)
    for kv in args:
        k, v = kv.split("=")
        subprocess.run(["./bin/px4-param", "set", k, v], cwd=px4_sitl.BUILD, check=True,
                       stdout=subprocess.DEVNULL)
        print("set", k, v)
    m = discover(fi, desc)
    ob = Onboarding(fi, m, desc)
    P, V = [], []
    ob.pilot.on_cycle = lambda _s: (P.append(truth.p.copy()), V.append(truth.v.copy()))
    # loop timing: wall time spent computing (between cycles) vs waiting for odometry
    waits, comps, mark = [], [], [None]
    orig_wait = fi.wait_next_cycle

    def timed_wait():
        t_in = time.perf_counter()
        if mark[0] is not None:
            comps.append(t_in - mark[0])
        orig_wait()
        mark[0] = time.perf_counter()
        waits.append(mark[0] - t_in)
    fi.wait_next_cycle = timed_wait
    t = time.time()
    res = ob.run()
    print(f"wall {time.time() - t:.0f} s ok={res.ok} warnings={res.warnings}")
    c, w = np.array(comps) * 1e3, np.array(waits) * 1e3
    print(f"loop: compute p50 {np.median(c):.1f} p95 {np.percentile(c, 95):.1f} max {c.max():.0f} ms; "
          f"wait p50 {np.median(w):.1f} p95 {np.percentile(w, 95):.1f} ms; cycles {len(c)}")
    print(f"late odometry: {fi.pacer.n_predicted} cycles flown on a predicted state, "
          f"longest prediction {fi.pacer.max_ahead * 1e3:.0f} ms")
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
        ii = np.flatnonzero(msk)
        dt = np.diff(L["t"][ii])
        j = int(np.argmax(e_est))
        print(f"     cycle dt max {dt.max() * 1e3:.0f} ms, >15 ms: {int((dt > 0.015).sum())}; max err at "
              f"t+{L['t'][ii[j]] - L['t'][ii[0]]:.2f} s, largest dt within 1 s before it: "
              f"{np.max(dt[max(0, j - 100):j], initial=0) * 1e3:.0f} ms")
    # time series of the last envelope step: along-track / cross-track / vertical error, speeds, tilt, thrust
    last = sorted({t for t in L["tag"] if t.startswith("envelope")})[-1:]
    if last:
        idx = np.flatnonzero([t == last[0] for t in L["tag"][:n]])
        vr, ve = L["v_ref"][idx], L["v"][idx]
        for i in range(0, len(idx), 15):
            j = idx[i]
            d = vr[i, :2] / max(np.linalg.norm(vr[i, :2]), 1e-6) if np.linalg.norm(vr[i, :2]) > 0.05 else np.array([1.0, 0.0])
            e = pe[j] - pr[j]
            print(f"   t {L['t'][j] - L['t'][idx[0]]:5.2f}  v_ref {np.linalg.norm(vr[i, :2]):4.2f} v {np.linalg.norm(ve[i, :2]):4.2f}"
                  f"  e_along {e[:2] @ d:+.2f} e_cross {e[0] * -d[1] + e[1] * d[0]:+.2f} e_z {e[2]:+.2f}"
                  f"  tilt {np.degrees(L['tilt'][j]):5.1f}  u {L['u'][j]:.3f}  d_hat {np.round(L['d_hat'][j], 2)}")
    px4_sitl.shutdown()


if __name__ == "__main__":
    main()
