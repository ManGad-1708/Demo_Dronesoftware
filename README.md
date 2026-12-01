# sar-autonomy

Hardware-agnostic autonomy stack for search-and-rescue multirotors: discover the hardware,
measure the airframe in an automatic onboarding flight, adapt controllers and speed limits
to it, and fly indoor/outdoor SAR missions.

- **BUILD_PLAN.md**: complete phase-by-phase plan, specs and acceptance tests
- **CLAUDE.md**: rules for Claude Code working in this repo

## Status
Phase 1 started: simulator (any rotor geometry), PX4-firmware stand-in, flight interface,
hardware discovery + Capability Manifest, two test airframes (Drone A small quad, Drone B
heavy hex).

## Quick start
```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -e .[dev]
python experiments/smoke_check.py
pytest -q
```
