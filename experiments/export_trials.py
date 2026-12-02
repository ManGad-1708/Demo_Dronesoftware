"""Bundle the two-drone trial traces for the website (docs/data/trials.js).

Reads results/trial_traces{,_mujoco,_px4}.json (written by experiments/two_drone_trial.py) and the
gate table of the matching results/trial_report*.md, and writes ``window.TRIALS = {...}``.

    python experiments/export_trials.py
"""
from __future__ import annotations

import json
import math
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RES = ROOT / "results"
OUT = ROOT / "docs" / "data" / "trials.js"
MAX_POINTS = 900
ENGINES = {"numpy": "", "mujoco": "_mujoco", "px4": "_px4"}
SHORT = {  # report criterion -> short label for the site
    "1.": "Correct capability manifest, no manual edits",
    "2.": "Onboarding accepted; hover thrust and thrust-to-weight within 5 %",
    "3.": "No safety trips, corridor kept, never above the speed limit",
    "4.": "Hidden payload caught; L1 lowers tracking error in wind",
    "5.": "Results logged side by side",
}


def _ffill(a: list) -> list:
    """Carry the last finite value over NaNs (there is no position reference while landing)."""
    out, last = [], 0.0
    for v in a:
        last = v if isinstance(v, (int, float)) and math.isfinite(v) else last
        out.append(last)
    return out


def gates(report: Path) -> list:
    out = []
    for crit, res in re.findall(r"^\| (\d\. [^|]+) \| (PASS|FAIL) \|$", report.read_text(encoding="utf-8"), re.MULTILINE):
        out.append([SHORT.get(crit[:2], crit.strip()), res == "PASS"])
    return out


def main() -> None:
    data = {}
    for eng, suf in ENGINES.items():
        tr, rep = RES / f"trial_traces{suf}.json", RES / f"trial_report{suf}.md"
        if not tr.exists():
            print("skip", eng, "(no traces)")
            continue
        d = json.loads(tr.read_text(encoding="utf-8"))
        d["gates"] = gates(rep) if rep.exists() else []
        for m in [m for x in d["drones"] for m in x["missions"]] + list(d["l1"].values()):
            k = -(-len(m["t"]) // MAX_POINTS)                       # keep each trace under MAX_POINTS
            for key in ("t", "x", "y", "xr", "yr", "speed", "err"):
                m[key] = _ffill(m[key])[::k]
        data[eng] = d
        print(eng, "missions", sum(len(x["missions"]) for x in d["drones"]), "gates", sum(g[1] for g in d["gates"]), "/", len(d["gates"]))
    OUT.write_text("window.TRIALS = " + json.dumps(data, separators=(",", ":")) + ";\n", encoding="utf-8")
    print(f"wrote {OUT} ({OUT.stat().st_size / 1024:.0f} KB)")


if __name__ == "__main__":
    main()
