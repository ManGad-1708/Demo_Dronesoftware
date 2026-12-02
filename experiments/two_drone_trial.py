"""Phase-1 gate: the two-drone trial (BUILD_PLAN task 1.8).

For Drone A (small quad) and Drone B (heavy hex), with the same code:
  discover -> onboard -> re-gate missions with the measured thrust-to-weight ->
  governor -> common course + own mission (A indoor corridor sweep, B outdoor
  lawnmower in 4 m/s wind with gusts) -> robustness (B with an unannounced
  +0.6 kg payload, L1 on vs off in wind).

Writes results/trial_report.md and plots. The simulator's ground truth is only
used here, to score what the autonomy identified and how it flew.

    python experiments/two_drone_trial.py [--quick] [--backend numpy|mujoco]

``--backend mujoco`` runs the same trial on the MuJoCo physics engine.
``--backend px4`` runs it on PX4 v1.17 SITL + Gazebo Harmonic through the ROS 2 / uXRCE-DDS flight
interface (BUILD_PLAN 2.6-2.8; Linux only, see experiments/px4_sitl.py). There, drone A is PX4's
x500 without GNSS (external-vision odometry) and drone B a generated 4.2 kg hexacopter.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sar_autonomy.discovery import discover, gate_missions, load_descriptor
from sar_autonomy.flight_interface import SimFlightInterface
from sar_autonomy.missions import (
    MissionRunner,
    common_rectangle,
    corridor_sweep,
    lawnmower,
    track_spacing,
)
from sar_autonomy.onboarding import Onboarding, fingerprint
from sar_autonomy.sim import MultirotorSim, SimFirmware, drone_a, drone_b

RESULTS = ROOT / "results"
SIM_CLASS = MultirotorSim
SUFFIX = ""
ENGINE = "numpy simulator"
DRONES = (drone_a, drone_b)
WIND = {"wind": (4.0, 0.0, 0.0), "gust_std": 1.0}
GREEN, BLACK, GREY = "#2a8a57", "#111111", "#9aa59f"      # site theme


def make_fi(af, seed=1, **kw):
    sim = SIM_CLASS(af, seed=seed, **kw)
    return SimFlightInterface(sim, SimFirmware(af, sim), seed=seed), sim


def _num(v, fmt="{:.4f}"):
    return "n/a" if v is None or not np.isfinite(v) else fmt.format(v)


class Truth:
    """Records the simulator's true state each cycle (for scoring only)."""

    def __init__(self, sim):
        self.sim, self.p, self.v = sim, [], []

    def __call__(self, _state):
        self.p.append(self.sim.p.copy())
        self.v.append(self.sim.v.copy())

    def arrays(self):
        return np.array(self.p), np.array(self.v)


@dataclass
class MissionScore:
    name: str
    completed: bool
    trips: list
    v_max: float
    binding: str
    peak_true: float
    max_err: float
    rms_err: float
    corridor_dev: float | None
    duration: float
    log: object = None
    truth: tuple = ()
    wind: bool = False
    use_l1: bool = True


@dataclass
class DroneReport:
    name: str
    af: object
    manifest: object
    onboarding: object
    missions: list[MissionScore] = field(default_factory=list)
    manifest_ok: bool = False
    manifest_notes: list[str] = field(default_factory=list)


def fly(af, vm, manifest, high_speed, name, wps, corridors=None, seed=7, use_l1=True, wind=False):
    fi, sim = make_fi(af, seed=seed, **(WIND if wind else {}))
    truth = Truth(sim)
    mr = MissionRunner(fi, vm, manifest, high_speed, use_l1=use_l1, on_cycle=truth)
    res = mr.run(name, wps, corridors)
    p, v = truth.arrays()
    nominal = ~np.array(res.log.fallback, bool)
    peak = float(np.linalg.norm(v[nominal][:, :2], axis=1).max())
    dev = None
    if corridors is not None:
        air = p[:, 2] > 0.5
        dev = float(max(corridors.distance(q[:2]) for q in p[air]))
    return MissionScore(name, res.completed, [t.reason for t in res.trips], res.v_max, res.limit.binding,
                        peak, res.max_track_err, res.rms_track_err, dev, res.duration_s, res.log, (p, v),
                        wind, use_l1)


def check_manifest(m, expect: dict) -> tuple[bool, list[str]]:
    notes, ok = [], True
    for k, want in expect.items():
        got = m.missions[k]["allowed"] if k in m.missions else getattr(m, k)
        if got != want:
            ok = False
            notes.append(f"{k}: expected {want}, got {got}")
    if m.warnings:
        ok = False
        notes += [f"warning: {w}" for w in m.warnings]
    return ok, notes


def run_drone(make, desc, expect, quick: bool, indoor: bool) -> DroneReport:
    af = make()
    fi, _ = make_fi(af)
    d = load_descriptor(ROOT / "airframes" / desc)
    m = discover(fi, d)
    rep = DroneReport(af.name, af, m, None)
    rep.manifest_ok, rep.manifest_notes = check_manifest(m, expect)
    t = time.time()
    ob = Onboarding(fi, m, d).run()
    print(f"[{af.name}] onboarding {time.time() - t:.0f} s wall: ok={ob.ok} u_hover={ob.vm.u_hover:.4f} "
          f"(truth {af.u_hover:.4f}) v_max={ob.v_max:.2f}", flush=True)
    rep.onboarding = ob
    ob.vm.save(RESULTS / f"vehicle_model_{af.name}{SUFFIX}.yaml")
    m.save(RESULTS / f"manifest_{af.name}{SUFFIX}.yaml")
    hs = gate_missions(m, ob.vm.thrust_to_weight)["high_speed"]["allowed"]
    rep.missions.append(fly(af, ob.vm, m, hs, "common course", common_rectangle(laps=1 if quick else 2)))
    if indoor:
        wps, cor = corridor_sweep(n_corridors=2 if quick else 4)
        rep.missions.append(fly(af, ob.vm, m, hs, "indoor corridor sweep", wps, cor))
    else:
        size = (60.0, 30.0) if quick else (120.0, 60.0)
        rep.missions.append(fly(af, ob.vm, m, hs, "outdoor lawnmower (wind)", lawnmower(m, size=size), wind=True))
    for s in rep.missions:
        print(f"  {s.name}: done={s.completed} trips={s.trips} peak={s.peak_true:.2f}/{s.v_max:.2f} "
              f"err max {s.max_err:.2f} rms {s.rms_err:.3f} corridor={s.corridor_dev}", flush=True)
    return rep


def robustness(rep_b: DroneReport, quick: bool) -> dict:
    af, m, vm = rep_b.af, rep_b.manifest, rep_b.onboarding.vm
    out = {}
    fi, _ = make_fi(af, seed=11)
    out["fp_same"] = fingerprint(fi, m, vm)
    fi, sim = make_fi(af, seed=12, extra_mass=0.6)
    out["fp_payload"] = fingerprint(fi, m, vm)
    out["payload_true_u_hover"] = sim.m * getattr(sim, "g", 9.81) / (af.n_motors * af.f_max)
    hs = gate_missions(m, vm.thrust_to_weight)["high_speed"]["allowed"]
    wps = common_rectangle(laps=1 if quick else 2)
    out["l1_on"] = fly(af, vm, m, hs, "common course, wind, L1 on", wps, wind=True, seed=21, use_l1=True)
    out["l1_off"] = fly(af, vm, m, hs, "common course, wind, L1 off", wps, wind=True, seed=21, use_l1=False)
    print(f"[robustness] fingerprint same={out['fp_same'].mismatch:.1%} payload={out['fp_payload'].mismatch:.1%}; "
          f"L1 on rms {out['l1_on'].rms_err:.3f} trips {out['l1_on'].trips} | "
          f"L1 off rms {out['l1_off'].rms_err:.3f} trips {out['l1_off'].trips}", flush=True)
    return out


# --------------------------------------------------------------------------- plots
def plot_mission(s: MissionScore, path: Path) -> None:
    L = s.log.arrays()
    p, v = s.truth
    t = L["t"] - L["t"][0]
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.2))
    pr = L["p_ref"]
    ax[0].plot(pr[:, 0], pr[:, 1], "--", color=GREY, lw=1, label="reference")
    ax[0].plot(p[:, 0], p[:, 1], lw=1.2, color=GREEN, label="flown (truth)")
    ax[0].set_aspect("equal", adjustable="datalim")
    ax[0].set(xlabel="x east (m)", ylabel="y north (m)", title="Path (top view)")
    ax[0].legend(loc="best", fontsize=8)
    ax[1].plot(t, np.linalg.norm(v[:, :2], axis=1), lw=1, color=GREEN, label="ground speed (truth)")
    ax[1].axhline(s.v_max, color=BLACK, ls="--", lw=1, label=f"governor v_max {s.v_max:.2f} m/s")
    ax[1].set(xlabel="time (s)", ylabel="m/s", title="Speed vs v_max")
    ax[1].legend(loc="lower center", fontsize=8)
    err = np.linalg.norm(L["p"] - L["p_ref"], axis=1)
    ax[2].plot(t, err, lw=1, color=GREEN)
    ax[2].set(xlabel="time (s)", ylabel="m", title="Tracking error |p_ref - p|")
    fig.suptitle(s.name)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def plot_l1(on: MissionScore, off: MissionScore, path: Path) -> None:
    fig, ax = plt.subplots(figsize=(8, 3.6))
    for s, c in ((on, GREEN), (off, BLACK)):
        L = s.log.arrays()
        t = L["t"] - L["t"][0]
        err = np.linalg.norm(L["p"] - L["p_ref"], axis=1)
        ax.plot(t, err, color=c, lw=1, label=f"L1 {'on' if s.use_l1 else 'off'} (rms {s.rms_err:.2f} m)")
    ax.axhline(1.0, color="0.4", ls=":", lw=1, label="runtime-assurance limit")
    ax.set(xlabel="time (s)", ylabel="tracking error (m)", title="Drone B, 4 m/s wind + gusts: L1 on vs off")
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def _trace(s: MissionScore, every: int = 10) -> dict:
    """A mission downsampled to 10 Hz for the website's interactive charts."""
    L = s.log.arrays()
    p, v = s.truth
    t = L["t"] - L["t"][0]
    err = np.linalg.norm(L["p"] - L["p_ref"], axis=1)
    r = lambda a, d=2: [round(float(x), d) for x in a[::every]]
    return {"name": s.name, "v_max": round(s.v_max, 2), "peak": round(s.peak_true, 2), "rms": round(s.rms_err, 3),
            "max_err": round(s.max_err, 2), "trips": len(s.trips), "t": r(t, 1), "x": r(p[:, 0]), "y": r(p[:, 1]),
            "xr": r(L["p_ref"][:, 0]), "yr": r(L["p_ref"][:, 1]), "speed": r(np.linalg.norm(v[:, :2], axis=1)),
            "err": r(err, 3)}


def write_traces(reps: list[DroneReport], rob: dict, path: Path) -> None:
    out = {"engine": ENGINE, "drones": [], "l1": {k: _trace(rob[k]) for k in ("l1_on", "l1_off")}}
    for r in reps:
        vm = r.onboarding.vm
        out["drones"].append({"name": r.name, "u_hover": [round(vm.u_hover, 4), round(r.af.u_hover, 4)],
                              "tw": [round(vm.thrust_to_weight, 3), round(r.af.thrust_to_weight, 3)],
                              "accepted": bool(r.onboarding.ok), "v_max": round(r.onboarding.v_max, 2),
                              "missions": [_trace(s) for s in r.missions]})
    fs, fp = rob["fp_same"], rob["fp_payload"]
    out["fingerprint"] = {"same": round(fs.mismatch, 4), "payload": round(fp.mismatch, 4),
                          "reid": round(fp.vm.u_hover, 4), "true": round(rob["payload_true_u_hover"], 4)}
    path.write_text(json.dumps(out, separators=(",", ":")), encoding="utf-8")


# --------------------------------------------------------------------------- report
def pct(a, b):
    return "n/a" if not np.isfinite(b) else f"{(a / b - 1) * 100:+.1f} %"


def write_report(reps: list[DroneReport], rob: dict, wall: float) -> tuple[str, dict]:
    gate = {}
    a, b = reps
    gate["1. Discovery gives the correct manifest with no manual edits"] = all(r.manifest_ok for r in reps)
    gate["2. Onboarding accepted; u_hover and thrust-to-weight within 5 % of truth"] = all(
        r.onboarding.ok and abs(r.onboarding.vm.u_hover / r.af.u_hover - 1) < 0.05
        and abs(r.onboarding.vm.thrust_to_weight / r.af.thrust_to_weight - 1) < 0.05 for r in reps)
    all_m = [s for r in reps for s in r.missions]
    no_trip = all(s.completed and not s.trips for s in all_m)
    corridor = all(s.corridor_dev is None or s.corridor_dev < 1.0 for s in all_m)
    speed = all(s.peak_true <= s.v_max + 1e-6 for s in all_m)
    gate["3. Zero RA trips, corridor never left (A), peak speed <= v_max"] = no_trip and corridor and speed
    fp_ok = rob["fp_same"].passed and not rob["fp_payload"].passed
    l1_ok = rob["l1_on"].rms_err < rob["l1_off"].rms_err and not rob["l1_on"].trips
    gate["4. Fingerprint catches the payload; L1 reduces tracking error in wind"] = fp_ok and l1_ok
    gate["5. Results logged side by side"] = True

    lines = [f"# Two-drone trial report ({ENGINE})", "",
             "Same code on two very different airframes; no hand tuning. Truth values come from the",
             "simulator and are used only for scoring.", ""]
    if SUFFIX == "_px4":
        lines += ["On PX4 the autonomy reaches the vehicle only through ROS 2 / uXRCE-DDS (CTBR setpoints out,",
                  "odometry and status in). Truth = the Gazebo model's SDF parameters (mass, rotor constants) and",
                  "its ground-truth pose; latency, rate-loop time constant and drag are not model parameters",
                  "in Gazebo, so they are identified only (n/a in the truth column). Each flight starts a fresh",
                  "PX4 + Gazebo instance with the vehicle on the ground.", ""]
    lines += [
             f"Wall time: {wall / 60:.1f} min.", "", "## Gate", "", "| Criterion | Result |", "| --- | --- |"]
    lines += [f"| {k} | {'PASS' if v else 'FAIL'} |" for k, v in gate.items()]

    lines += ["", "## 1. Discovery (Capability Manifest)", "",
              "| | Drone A | Drone B |", "| --- | --- | --- |"]
    rows = [("Frame / motors", lambda r: f"{r.manifest.frame_type} / {r.manifest.motor_count}"),
            ("Estimator", lambda r: r.manifest.estimator),
            ("Obstacle sensor, d_sense", lambda r: f"{r.manifest.obstacle_sensor}, {r.manifest.d_sense_m:.0f} m"),
            ("Detection cameras", lambda r: ", ".join(c["type"] for c in r.manifest.detection_cameras)),
            ("Missions before onboarding", lambda r: ", ".join(k for k, v in r.manifest.missions.items() if v["allowed"])),
            ("Manifest check", lambda r: "correct" if r.manifest_ok else "; ".join(r.manifest_notes))]
    lines += [f"| {n} | {f(a)} | {f(b)} |" for n, f in rows]

    lines += ["", "## 2. Onboarding: identified vs truth", "",
              "| Parameter | A identified | A truth | A error | B identified | B truth | B error |",
              "| --- | --- | --- | --- | --- | --- | --- |"]

    def ob_rows(r):
        vm, af = r.onboarding.vm, r.af
        eff = 1.96 * af.motor_tau
        return [
            ("u_hover", f"{vm.u_hover:.4f}", f"{af.u_hover:.4f}", pct(vm.u_hover, af.u_hover)),
            ("thrust-to-weight", f"{vm.thrust_to_weight:.3f}", f"{af.thrust_to_weight:.3f}",
             pct(vm.thrust_to_weight, af.thrust_to_weight)),
            ("latency (ms)", f"{vm.latency * 1000:.1f}", _num(af.latency * 1000, "{:.0f}"),
             _num((vm.latency - af.latency) * 1000, "{:+.1f} ms")),
            ("tau_rate (ms)", f"{vm.tau_rate * 1000:.1f}", _num(eff * 1000, "{:.0f} (rate loop)"), pct(vm.tau_rate, eff)),
            ("drag_k (1/m)", f"{vm.drag_k:.4f}", _num(af.drag_quad / af.mass), pct(vm.drag_k, af.drag_quad / af.mass)),
            ("u_hover, climb-pulse cross-check", f"{r.onboarding.u_hover_pulse:.4f}", f"{af.u_hover:.4f}",
             pct(r.onboarding.u_hover_pulse, af.u_hover)),
        ]
    for (n, ai, at, ae), (_, bi, bt, be) in zip(ob_rows(a), ob_rows(b)):
        lines.append(f"| {n} | {ai} | {at} | {ae} | {bi} | {bt} | {be} |")

    lines += ["", "Derived limits and envelope ramp:", "",
              "| | Drone A | Drone B |", "| --- | --- | --- |"]
    der = [("onboarding accepted", lambda r: "yes" if r.onboarding.ok else
            "NO: " + "; ".join(r.onboarding.warnings)),
           ("max tilt", lambda r: f"{np.degrees(r.onboarding.vm.max_tilt_rad):.1f} deg"),
           ("a_max_lat", lambda r: f"{r.onboarding.vm.a_max_lat:.2f} m/s^2"),
           ("high_speed mode", lambda r: "allowed" if r.onboarding.high_speed_allowed else "gated off (TW < 2)"),
           ("governor v_max", lambda r: f"{r.onboarding.v_max:.2f} m/s ({r.missions[0].binding})"),
           ("envelope 30/60/80 % max error", lambda r: " / ".join(f"{e['max_err']:.2f} m" for e in r.onboarding.envelope)),
           ("onboarding flight time", lambda r: f"{r.onboarding.duration_s:.0f} s")]
    lines += [f"| {n} | {f(a)} | {f(b)} |" for n, f in der]

    lines += ["", "## 3. Missions", "",
              "| Drone | Mission | Completed | RA trips | v_max (m/s) | Peak speed, truth (m/s) | Max / RMS tracking error (m) | Corridor max deviation (m) |",
              "| --- | --- | --- | --- | --- | --- | --- | --- |"]
    for r in reps:
        for s in r.missions:
            cor = f"{s.corridor_dev:.2f} (limit 1.0)" if s.corridor_dev is not None else ""
            lines.append(f"| {r.name} | {s.name} | {'yes' if s.completed else 'no'} | {len(s.trips)} | "
                         f"{s.v_max:.2f} | {s.peak_true:.2f} | {s.max_err:.2f} / {s.rms_err:.3f} | {cor} |")
    lines += [""]
    for i, r in enumerate(reps):
        for j, s in enumerate(r.missions):
            lines.append(f"![{r.name} {s.name}](mission{SUFFIX}_{i}_{j}.png)")
    lines += ["", f"Lawnmower track spacing (0.8 x thermal swath at 30 m): {track_spacing(b.manifest, 30.0):.1f} m.", ""]

    fs, fp = rob["fp_same"], rob["fp_payload"]
    lines += ["## 4. Robustness (Drone B)", "",
              "| Test | Result |", "| --- | --- |",
              (f"| Fingerprint, same airframe | u_hover {fs.u_hover_measured:.4f} vs stored {fs.u_hover_stored:.4f} "
              f"({fs.mismatch:.1%}) -> {'pass' if fs.passed else 'mismatch'} |"),
              (f"| Fingerprint, unannounced +0.6 kg | u_hover {fp.u_hover_measured:.4f} vs stored {fp.u_hover_stored:.4f} "
              f"({fp.mismatch:.1%}) -> {'pass' if fp.passed else 'mismatch: re-identified'}; new u_hover "
              f"{fp.vm.u_hover:.4f} vs true {rob['payload_true_u_hover']:.4f} ({pct(fp.vm.u_hover, rob['payload_true_u_hover'])}) |")]
    for key in ("l1_on", "l1_off"):
        s = rob[key]
        lines.append(f"| {s.name} | RMS {s.rms_err:.3f} m, max {s.max_err:.2f} m, trips: "
                     f"{'; '.join(s.trips) if s.trips else 'none'} |")
    lines += ["", f"![L1 on vs off](l1_wind{SUFFIX}.png)", ""]
    return "\n".join(lines) + "\n", gate


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true", help="shorter missions (for CI)")
    ap.add_argument("--backend", choices=["numpy", "mujoco", "px4"], default="numpy")
    args = ap.parse_args()
    global SIM_CLASS, SUFFIX, ENGINE, DRONES, make_fi
    if args.backend == "mujoco":
        from sar_autonomy.sim.mujoco_sim import MujocoMultirotorSim
        SIM_CLASS, SUFFIX, ENGINE = MujocoMultirotorSim, "_mujoco", "MuJoCo physics backend"
    elif args.backend == "px4":
        import px4_sitl
        make_fi, SUFFIX, ENGINE = px4_sitl.make_fi, "_px4", "PX4 v1.17 SITL + Gazebo Harmonic"
        DRONES = (px4_sitl.px4_drone_a, px4_sitl.px4_drone_b)
    RESULTS.mkdir(exist_ok=True)
    t0 = time.time()
    rep_a = run_drone(DRONES[0], "drone_a.yaml", {"motor_count": 4, "estimator": "visual_inertial_odometry",
                                                    "indoor_search": True, "outdoor_search": False, "night": False}, args.quick, True)
    rep_b = run_drone(DRONES[1], "drone_b.yaml", {"motor_count": 6, "estimator": "lidar_inertial_odometry",
                                                    "indoor_search": True, "outdoor_search": True, "night": True}, args.quick, False)
    rob = robustness(rep_b, args.quick)
    if args.backend == "px4":
        px4_sitl.shutdown()
    for i, r in enumerate((rep_a, rep_b)):
        for j, s in enumerate(r.missions):
            plot_mission(s, RESULTS / f"mission{SUFFIX}_{i}_{j}.png")
    plot_l1(rob["l1_on"], rob["l1_off"], RESULTS / f"l1_wind{SUFFIX}.png")
    write_traces([rep_a, rep_b], rob, RESULTS / f"trial_traces{SUFFIX}.json")
    text, gate = write_report([rep_a, rep_b], rob, time.time() - t0)
    (RESULTS / f"trial_report{SUFFIX}.md").write_text(text, encoding="utf-8")
    print("\n".join(f"{'PASS' if v else 'FAIL'}  {k}" for k, v in gate.items()))
    print(f"report: {RESULTS / f'trial_report{SUFFIX}.md'}")
    return 0 if all(gate.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
