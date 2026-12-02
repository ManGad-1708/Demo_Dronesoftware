# CLAUDE.md — working rules for this repo

This repo builds a hardware-agnostic autonomy stack for search-and-rescue multirotors.
The full plan, specs and acceptance tests are in **BUILD_PLAN.md**. Read it first.

## How to work
- Work **phase by phase, task by task**, in the order of BUILD_PLAN.md. Don't start a
  phase until the previous phase's gate passes; if a gate fails, report why and propose
  fixes instead of moving on.
- After each task: run `pytest -q`, fix failures, then commit with a message like
  `1.3: controller + L1`.
- Specs in BUILD_PLAN.md §3 (manifest, degradation table, Vehicle Model, gain rules, L1,
  governor, runtime assurance) are contracts. If you need to change one, update
  BUILD_PLAN.md in the same commit and say why.
- When a task finishes, show the user the key numbers (e.g. identified vs true values),
  not just "done".

## Hard rules
- Autonomy code **must not import** `sar_autonomy.sim` (ground truth). Only
  `SimFlightInterface` and experiment scripts may. `test_no_sim_leak` in `tests/` enforces it.
- Never hard-code a specific airframe's mass, thrust, gains or speeds in autonomy code;
  everything comes from the Capability Manifest or the Vehicle Model.
- Core logic lives in `sar_autonomy/` and stays ROS-free; ROS 2 packages are thin wrappers.
- Ask the user before any `sudo` command or system-wide install; print the commands first.
- This may run on a low-RAM laptop: never launch Gazebo with the GUI unless asked
  (use `HEADLESS=1`), run one SITL vehicle at a time, and keep experiment runs short.
- Don't commit large files (bags, ulogs, model weights, videos). Exception, at the user's
  request: the small re-encoded showcase clips in `docs/videos/` (keep each under ~2 MB).

## Commands
- Install: `pip install -e .[dev]`
- Tests: `pytest -q`
- Smoke check: `python experiments/smoke_check.py`
- Phase-1 gate (once built): `python experiments/two_drone_trial.py`

## Conventions
- Core frames: world ENU (x east, y north, z up), body FLU (x fwd, y left, z up).
  PX4 uses NED/FRD: convert only in the PX4 flight-interface backend.
- SI units everywhere. Python ≥ 3.10, type hints, ruff.
