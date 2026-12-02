# sar-autonomy

Hardware-agnostic autonomy stack for search-and-rescue multirotors: discover the hardware,
measure the airframe in an automatic onboarding flight, adapt controllers and speed limits
to it, and fly indoor/outdoor SAR missions.

- **BUILD_PLAN.md**: phase-by-phase plan, specs (contracts) and acceptance tests, with the
  changes made while building and why
- **CLAUDE.md**: rules for Claude Code working in this repo
- **results/**: reports of every gate run (`trial_report*.md`, `random_airframes*.md`,
  `phase3_report.md`, `sar_report.md`) and ground-station replay pages (`gcs_*.html`)

## Status

| Phase | State | Evidence |
| --- | --- | --- |
| 1 Adaptation core (numpy simulator) | done, gate passes | `results/trial_report.md`, `results/random_airframes.md` (20/20) |
| 2 Second simulator | done on **MuJoCo** in place of PX4 SITL + Gazebo; gate passes | `results/trial_report_mujoco.md`, `results/random_airframes_mujoco.md` |
| 2 ROS 2 / PX4 packages | written, PX4 message logic unit-tested; **not run** (needs Ubuntu + ROS 2 + PX4) | `sar_autonomy/px4_bridge.py`, `ros2_ws/`, `scripts/setup_dev.sh` |
| 3 Perception, mapping, planning | done on MuJoCo; gate passes | `results/phase3_report.md` |
| 4 SAR mission layer | done on MuJoCo | `results/sar_report.md`, `results/gcs_*.html` |
| 5 Learned adaptation (optional) | not started | needs GPU training; L1 baseline already 100 % on random airframes |
| 6 Real hardware | not started | needs airframes, Pixhawk, Jetson, safety pilot |

The same autonomy code flies on both simulators; only the backend behind
`FlightInterface` changes. Nothing in `sar_autonomy/` (outside `sim/` and the two
simulator flight interfaces) may import the simulator: `tests/test_starter.py::test_no_sim_leak`.

## Quick start (Windows or Linux)

```bash
python -m venv --system-site-packages .venv      # system site packages: reuse an installed MuJoCo
.venv/Scripts/python -m pip install -e .[dev]    # Linux: .venv/bin/python
.venv/Scripts/python -m pytest -q                # ~2 min
```

## Experiments

| Command | What it shows | Wall time (8 cores) |
| --- | --- | --- |
| `python experiments/two_drone_trial.py` | Phase-1 gate: discover, onboard, fly, robustness | ~1 min |
| `python experiments/two_drone_trial.py --backend mujoco` | the same on MuJoCo | ~1 min |
| `python experiments/random_airframes.py [--backend mujoco]` | 20 random quads/hexes/octos | ~2 min |
| `python experiments/phase3_navigation.py` | obstacle courses, fog, exploration, GNSS handover | ~2 min |
| `python experiments/sar_scenarios.py` | mock SAR missions, injected faults, detector evaluation | ~6 min |

## Layout

```
sar_autonomy/            core, ROS-free
  discovery.py           probe -> Capability Manifest, mission gating
  vehicle_model.py       Vehicle Model (what onboarding measured)
  onboarding.py          system identification sequence + pre-flight fingerprint
  control.py             CTBR position controller + L1 adaptive term
  governor.py            speed limit from what the drone can sense and stop within
  assurance.py           runtime assurance (Simplex) monitor + fallback
  trajectory.py, pilot.py, missions.py
  sensors.py, perception.py, mapping.py, planning.py, navigation.py, estimation.py
  perception_sar.py, bt.py, sar_mission.py, gcs.py
  frames.py, px4_bridge.py      ENU/FLU <-> NED/FRD and PX4 message logic
  flight_interface.py           FlightInterface + numpy-simulator backend
  flight_interface_mujoco.py    MuJoCo backend (flight control + sensors)
  sim/                   ground truth: numpy and MuJoCo simulators, sensor models, worlds
experiments/             gate scripts (write to results/)
ros2_ws/src/             ROS 2 packages for PX4 (not run on the dev machine)
```
