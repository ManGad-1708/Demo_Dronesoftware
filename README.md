# SAR Autonomy: a hardware-agnostic autonomy stack for search-and-rescue drones

One autonomy stack that can be bolted onto **any multirotor**. It discovers the hardware, flies a
short automatic onboarding flight to **measure the airframe**, derives every controller gain and
speed limit from what it measured, and then flies **indoor and outdoor search-and-rescue
missions**: mapping buildings, avoiding obstacles, finding people with depth and thermal cameras,
and coming home on low battery, lost datalink, faults or operator command.

> **Showcase website: <https://sar-autonomy.vercel.app>.** An interactive overview: the pipeline step by
> step, the two-drone trial on all three simulators (pick a simulator, drone and flight; scrub or play
> it back), a live speed-governor calculator, a replay of the drone crossing an unknown obstacle course
> in fog, and the search-mission replays with injectable faults. The source is the static site in
> [`docs/`](docs) (open `docs/index.html` straight from disk). Every push to `main` redeploys it automatically on Vercel.

> **Status in one line:** Phases 1–4 of the build plan are implemented and pass their acceptance
> gates **in simulation** (a NumPy simulator and an independent **MuJoCo** backend, which stands in for
> PX4 SITL + Gazebo). The **two-drone trial also runs on PX4 v1.17 SITL + Gazebo Harmonic**
> (WSL 2, ROS 2 Jazzy, uXRCE-DDS) and passes all 5 gate criteria there; hover thrust is identified
> within 0.1 % on both drones (see [§3](#3-headline-results)). The SAR mission layer has not yet been flown on PX4. Nothing has flown on
> real hardware.

---

### Watch it fly

Recorded from the MuJoCo simulation (`experiments/watch_mujoco.py`). Click to play on GitHub, or watch them all on
the [website](https://sar-autonomy.vercel.app/#watch).

| [![Indoor search](docs/videos/building.jpg)](docs/videos/building.mp4) | [![Outdoor thermal search](docs/videos/field.jpg)](docs/videos/field.mp4) | [![Obstacle course](docs/videos/course.jpg)](docs/videos/course.mp4) |
| --- | --- | --- |
| **Indoor search** (8×): Drone A maps building 0, confirms all 4 people, flies home | **Outdoor thermal search** (8×): Drone B at 30 m in wind, all 5 people, ignores hot decoys | **Obstacle course** (real time): depth camera only, no prior map, no collisions |

## Contents

1. [The idea](#1-the-idea)
2. [How it works](#2-how-it-works)
3. [Headline results](#3-headline-results)
4. [Task-by-task status](#4-task-by-task-status)
5. [Main components](#5-main-components)
6. [Running it](#6-running-it)
7. [Changes made to the plan while building, and why](#7-changes-made-to-the-plan-while-building-and-why)
8. [Limitations and next steps](#8-limitations-and-next-steps)
9. [Repository layout](#9-repository-layout)

---

## 1. The idea

Most drone autonomy is tuned by hand for one airframe. Search-and-rescue teams use whatever
drones they have: small indoor quads, heavy outdoor hexes, drones with a changed battery or an
extra payload. This project asks: **can the same code fly all of them safely, with no hand
tuning?**

The answer it implements:

- A human writes a short **drone descriptor**: frame geometry, propeller size, which sensors are
  mounted where, a tilt limit. **No mass, no thrust curve, no gains.**
  (See [`airframes/drone_a.yaml`](airframes/drone_a.yaml).)
- **Discovery** probes the flight controller and sensors and writes a **Capability Manifest**:
  what the drone has, which estimator to use, and which missions it may fly.
- An automatic **onboarding flight** (about 90 s) measures what matters: hover thrust, command
  latency, rate-loop lag and drag. These go into a **Vehicle Model**.
- **Every** controller gain, acceleration limit and speed limit is computed from the Vehicle Model.
  A better sensor, more thrust or lower latency raises the limits automatically; a heavier
  payload or a laggier airframe lowers them.
- A **pre-flight fingerprint** (a few seconds of hover before every flight) checks the drone is
  still the one that was measured, and re-identifies it if not.

## 2. How it works

```mermaid
flowchart LR
  subgraph once["Once per airframe"]
    D[Drone descriptor<br/>human-written YAML] --> DI[Discovery] --> M[Capability manifest] --> O[Onboarding flight<br/>system identification] --> VM[Vehicle model]
  end
  subgraph loop["Every flight, 100 Hz"]
    SM[SAR mission<br/>behaviour tree + monitors] --> N[Navigation<br/>map, plan, explore] --> G[Speed governor] --> C[Controller + L1] --> RA[Runtime assurance] --> FI[FlightInterface]
  end
  P[Perception<br/>depth/LiDAR → map, sensing range<br/>thermal/RGB → victims] --> N
  P --> SM
  P --> G
  M -- mission gating --> SM
  VM -- every gain and limit --> G
  VM --> C
  VM --> RA
  FI --> S1[NumPy sim]
  FI --> S2[MuJoCo]
  FI --> S3[PX4 SITL + Gazebo<br/>two-drone trial runs]
```

- **Control** is by collective thrust + body rates (CTBR), the lowest common interface every
  flight controller offers. An **L1 adaptive** term estimates unmodelled forces (wind, payload,
  wrong drag) and cancels them.
- **Runtime assurance** (a Simplex architecture) watches tracking error, tilt, NaNs and estimator
  health. If any bound is crossed it switches to a conservative hold-position controller and tells
  the mission layer, which decides whether to resume, return or land.
- The **speed governor** enforces one rule: *the drone must always be able to stop inside what it
  can currently see*, `v·t_react + v²/(2·a_brake) ≤ d_sense − 1 m`. The sensing range `d_sense` is
  measured live, so fog or clutter slows the drone down by itself.
- **Navigation** builds a 2-D occupancy map and distance field from depth or LiDAR frames, plans
  with A* plus clearance-preserving shortcuts, re-checks the path four times a second, and explores
  unknown buildings by flying to frontiers (the edge between mapped and unmapped space).
- **The SAR mission** is a behaviour tree: pre-flight fingerprint → takeoff → search (frontier
  exploration indoors, lawnmower coverage outdoors) → candidate → re-observe from a second viewpoint
  → confirm → report → resume. Monitors for battery, datalink, faults, operator commands and the
  time budget can interrupt it at any point.
- **Everything above the `FlightInterface` is identical** on every backend. Autonomy code is not
  allowed to import the simulator; a test enforces this.

## 3. Headline results

All from simulation. Ground truth is used only for scoring, never by the autonomy code.

| What | Result | Report |
| --- | --- | --- |
| Hover-thrust identification, two very different drones | within **0.1 %** of truth; thrust-to-weight within 0.1 % | [`trial_report_mujoco.md`](results/trial_report_mujoco.md) |
| Latency identification | within **2–8 ms** of truth on every airframe | same, plus random airframes |
| Random quads / hexes / octos (0.65–7.7 kg, thrust-to-weight 1.8–5), no tuning | **20 / 20** (NumPy), **8 / 8** (MuJoCo); target ≥ 90 % | [`random_airframes.md`](results/random_airframes.md), [`random_airframes_mujoco.md`](results/random_airframes_mujoco.md) |
| Unannounced +0.6 kg payload | fingerprint flags a 14 % hover-thrust change and re-identifies (0.6036 vs truth 0.6037) | [`trial_report_mujoco.md`](results/trial_report_mujoco.md) |
| L1 adaptive control in 4 m/s wind + gusts | RMS error **0.40 m** with L1 vs 0.51 m without (which tripped runtime assurance) | same |
| Unknown obstacle courses, depth camera only, no prior map | **20 / 20** arrived, **0 collisions** | [`phase3_report.md`](results/phase3_report.md) |
| Speed limit in fog (same course) | **5.81 → 2.77 → 1.47 m/s** in clear air / 8 m / 5 m visibility | same |
| Frontier exploration of 3 test buildings (400 s) | **99.4–99.5 %** of the floor mapped, 0 collisions | same |
| Flying out of and back into a building (GNSS lost indoors) | largest position-estimate jump **6 cm** | same |
| Mock SAR missions (5 buildings, 4 open fields with hot decoys) | **39 / 40 victims found (98 %)**, mean position error **0.17 m**, **0 collisions** in 13 missions | [`sar_report.md`](results/sar_report.md) |
| Injected events: low battery, datalink loss, estimator fault, operator pause / go-to / RTL | **all handled correctly** | same |
| Thermal person detector (classical) on simulated frames | precision **0.91**, recall **0.99** | same |

**On PX4 v1.17 SITL + Gazebo Harmonic** ([`trial_report_px4.md`](results/trial_report_px4.md)). Drone A is
PX4's x500 with GNSS off (EKF2 fuses Gazebo odometry as external vision, standing in for VIO); drone B
is a generated 4.2 kg hexacopter (no hex ships with PX4 for Gazebo Harmonic). Every flight starts a
fresh PX4 + Gazebo instance; the autonomy talks to PX4 only through ROS 2 / uXRCE-DDS.

| Criterion | PX4 result |
| --- | --- |
| 1. Correct manifest, no manual edits | **pass** (quad_x / VIO, hex_x / LIO, missions gated correctly) |
| 2. Onboarding accepted; hover thrust and thrust-to-weight within 5 % | **pass**: both accepted; hover thrust 0.5919 vs 0.5916 (A) and 0.5277 vs 0.5272 (B); thrust-to-weight within 0.1 %; envelope max error 0.17 m (A) and 0.13 m (B), limit 0.5 m |
| 3. No safety trips, corridor kept, peak ≤ limit | **pass**: no trips; corridor deviation 0.12 m of 1.0 m; peaks 4.82 / 4.85 m/s (A) and 4.78 / 4.89 m/s (B) under the 5.0 m/s limit |
| 4. Payload caught; L1 helps in wind | **pass**: +14.2 % hover-thrust change caught, re-identified to 0.6026 (truth 0.6026); in wind, L1 RMS 0.12 m vs 0.29 m without |
| 5. Results logged | **pass** |

The first PX4 runs passed 3 / 5: drone B's envelope test tracked 0.59 m against the 0.5 m limit,
so it capped itself at 1.5 m/s. Two PX4 settings for the generated hexacopter fixed that (the autonomy
code and the gate thresholds are unchanged):
- `EKF2_GPS_DELAY 0`: Gazebo's GNSS has no latency, but PX4 assumed 110 ms, so the estimate ran
  about 0.12 s ahead of the true position (0.4 m at 3 m/s);
- roll / pitch rate gains P 0.25, I 0.3, D 0.005 (defaults 0.15 / 0.2 / 0.003): the hex has about 4×
  the x500's inertia for about 3× its roll torque. The onboarding-identified rate-loop time constant
  went from 79 ms to 46 ms, and the envelope error from 0.59 m to 0.13 m.

**Random airframes on PX4** ([`random_airframes_px4.md`](results/random_airframes_px4.md)): the first 8
of the seed-0 airframes from the NumPy / MuJoCo runs (0.8–6.9 kg quads, hexes and octos), each turned
into a Gazebo model plus a PX4 airframe (`experiments/px4_sitl.py:px4_random`). Their PX4 rate gains
come from one rule, PX4's x500 defaults scaled by control authority (it reproduces drone B's
flight-tested gains), and rotor drag is scaled to the x500's per kg. **6 / 8 passed** (hover thrust
within 0.2 %, every course flown without a trip, peaks under the limit); `rand02` and `rand07` capped
their own speed during onboarding. Flown alone, both pass. The cause is timing: PX4's odometry over
uXRCE-DDS arrives unevenly (25–40 % of 10 ms cycles run long, with occasional 0.13–0.24 s gaps even
with the control loop doing nothing), and a gap at 4–5 m/s costs most of the 0.5 m envelope margin.
A second bug was found and fixed after that run: the fit worker process started inside the first
fit, blocking the loop for 0.25 s in flight; it now starts on the ground. A re-run was cut short when
the WSL session was stopped for lack of memory.

Running on PX4 also surfaced real-time problems the lock-stepped simulators cannot show; they are
fixed in the code:
- the identification fits (about 1 s of CPU) paused the setpoint stream, so PX4 left offboard mode
  and landed. The fits now run in a worker process while the pilot keeps holding position;
- the 100 Hz loop is paced on PX4's odometry clock on a fixed 10 ms grid;
- with no GNSS, PX4 cannot correct the simulated magnetometer's declination, so drone A takes its yaw
  from vision;
- Gazebo's model origin sits 0.24 m below the x500's body, which made ground-truth speed read up to
  0.3 m/s high while pitching. Scoring now uses the body (`base_link`).

Ground-station replays of a full indoor and outdoor mission:
[`results/gcs_indoor.html`](results/gcs_indoor.html), [`results/gcs_outdoor.html`](results/gcs_outdoor.html).

## 4. Task-by-task status

The full plan, with the specs every phase relies on, is in [`BUILD_PLAN.md`](BUILD_PLAN.md).
Legend: ✅ done · 🔁 done with a substitute (reason given) · 📝 code written, not run · ⬜ not done.

### Phase 1: adaptation core in a Python simulator ✅ gate passes

| Task | What | Status | Notes |
| --- | --- | --- | --- |
| 1.1 | `vehicle_model.py`: Vehicle Model dataclass, defaults, derived fields, YAML | ✅ | round-trip test |
| 1.2 | `governor.py`: speed limit from stopping distance, drag, envelope, mode cap | ✅ | matches the plan's three reference values |
| 1.3 | `control.py`: CTBR position controller + L1 adaptive term + attitude mode | ✅ | hover test passes; vertical gain changed (see §7) |
| 1.4 | `assurance.py`: runtime assurance (Simplex) | ✅ | NaN / large-error trips, fallback holds |
| 1.5 | `onboarding.py`: system-identification flight + pre-flight fingerprint | ✅ | second-order rate fit (see §7) |
| 1.6 | `trajectory.py`: trapezoidal velocity profiles | ✅ | never exceeds limits |
| 1.7 | `missions.py`: 100 Hz mission runner; rectangle, corridor sweep, lawnmower | ✅ | runs on both drones |
| 1.8 | `experiments/two_drone_trial.py`: the Phase-1 gate | ✅ | all 5 criteria pass |
| 1.9 | `experiments/random_airframes.py`: 20 random airframes | ✅ | 20 / 20 |
| 1.10 | test suite | ✅ | 75 tests pass |

### Phase 2: second simulator, ROS 2 + PX4

| Task | What | Status | Notes |
| --- | --- | --- | --- |
| 2.1 | `scripts/setup_dev.sh` (ROS 2 Jazzy, PX4, Gazebo, XRCE-DDS) + `Makefile` | ✅ | run in WSL 2 (Ubuntu-24.04): ROS 2 Jazzy, **PX4 v1.17.0** (v1.15 doesn't support 24.04), Gazebo Harmonic 8.15, XRCE-DDS Agent 2.4.3 |
| 2.2 | `sar_interfaces` messages | ✅ | built with colcon |
| 2.3 | PX4 flight interface over `px4_msgs` | ✅ | PX4 v1.17 SITL, Gazebo x500: arm → offboard → climb 2.00 m → hover 0.02–0.04 m from target → land → disarm (`bash scripts/px4_sitl_hover.sh`) |
| 2.4 | ENU/FLU ↔ NED/FRD frame conversions | ✅ | round-trip tests |
| 2.5 | ROS 2 node + launch file | 📝 | built; the full-stack node and launch file have not been run on PX4 yet |
| 2.6 | Two airframes in the second simulator | ✅ | Gazebo: PX4's x500 (GNSS off, vision odometry) + a generated 4.2 kg hexacopter, payload variant and gusty wind world (`scripts/px4_sitl_assets.py`); also MuJoCo |
| 2.7 | Two-drone trial in the second simulator | ✅ | MuJoCo: 5 / 5 criteria. **PX4 SITL + Gazebo: 5 / 5** (see §3) |
| 2.8 | Random airframes in the second simulator | 🔁 | MuJoCo: 8 / 8. **PX4 SITL + Gazebo: 6 / 8** (target 90 %); both misses are intermittent real-time effects, see below |
| 2.9 | ArduPilot backend (optional) | ⬜ | optional in the plan |

### Phase 3: perception, estimation, mapping, planning ✅ gate passes (on MuJoCo)

| Task | What | Status | Notes |
| --- | --- | --- | --- |
| 3.1 | Sensor models | 🔁 | ray-cast depth camera, 3-D LiDAR, thermal camera, GNSS and drifting odometry in MuJoCo, instead of Gazebo plugins |
| 3.2 | Visual / LiDAR-inertial odometry | 🔁 | simulated drifting odometry stands in for OpenVINS / FAST-LIO2 |
| 3.3 | Indoor/outdoor GNSS handover | ✅ | 6 cm largest jump |
| 3.4 | Local map + coverage grid | 🔁 | 2-D occupancy grid + distance field on CPU (nvblox needs an NVIDIA GPU) |
| 3.5 | Live sensing range + online governor | ✅ | speed limit drops in fog |
| 3.6 | Local planner: 20 courses, zero collisions | 🔁 | A* + shortcuts + replanning instead of an EGO-Planner port; 20 / 20 |
| 3.7 | Frontier exploration | ✅ | 99 %+ of each building |

### Phase 4: search-and-rescue mission layer ✅ gate passes (on MuJoCo)

| Task | What | Status | Notes |
| --- | --- | --- | --- |
| 4.1 | Trained YOLO detector (RGB + thermal) | 🔁 | no GPU or labelled dataset: classical thermal detector (P 0.91 / R 0.99) + an RGB detector emulator with a realistic error model |
| 4.2 | Tracking, multi-view confirmation, geolocation | ✅ | mean error 0.17 m (target < 2 m) |
| 4.3 | Mission behaviour tree | ✅ | Python behaviour tree (`bt.py`) |
| 4.4 | Battery / datalink / fault / operator monitors | ✅ | all four injections pass |
| 4.5 | Ground station | ✅ | Python API + self-contained HTML replay |
| 4.6 | Mock SAR scenarios (≥ 90 % found, 0 collisions) | 🔁 | MuJoCo instead of Gazebo: 98 % found, 0 collisions |

### Phases 5–6

| Phase | Status | Notes |
| --- | --- | --- |
| 5 Learned adaptation (optional) | ⬜ | needs GPU training; the L1 baseline already flies 100 % of random airframes |
| 6 Real hardware | ⬜ | needs airframes, a Pixhawk, a companion computer and a safety pilot |

## 5. Main components

All core logic is in [`sar_autonomy/`](sar_autonomy) and is ROS-free, so it runs and is tested anywhere.

| Component | Files | What it does |
| --- | --- | --- |
| Discovery | `discovery.py` | Probes flight controller and sensors → Capability Manifest; picks the estimator; gates missions (indoor needs depth/LiDAR, outdoor needs GNSS, high-speed needs forward sensing **and** thrust-to-weight ≥ 2, night needs thermal). |
| Vehicle Model | `vehicle_model.py` | The single source for every gain and limit: hover thrust, thrust-to-weight, latency, rate-loop lag, drag, tilt and acceleration limits, sensing range. Saved as YAML. |
| Onboarding | `onboarding.py` | Lift-off ramp → hover → rate doublets (second-order + delay fit) → climb pulse cross-check → level dash (drag fit) → envelope ramp at 30 / 60 / 80 %. Aborts safely if runtime assurance trips. Fingerprint before every flight. |
| Controller + L1 | `control.py`, `pilot.py`, `trajectory.py` | Position controller producing thrust + body rates, gains from the Vehicle Model; L1 adaptive disturbance estimate; trapezoidal trajectories with acceleration lead so the drone doesn't overshoot. |
| Runtime assurance | `assurance.py` | Trips on tracking error, excess tilt, NaNs or an unhealthy estimator; switches to a hold-position fallback with halved gains. |
| Speed governor | `governor.py` | Stopping-distance speed limit, capped by drag-limited top speed, the onboarding envelope and a 5 m/s cap when high-speed mode is gated off. |
| Perception | `sensors.py`, `perception.py` | Range images and thermal frames; live sensing range from how quickly valid depth returns drop off with distance (fog) and free distance ahead (clutter). |
| Mapping | `mapping.py` | Log-odds 2-D occupancy grid of the flight band, distance field (ESDF), coverage grid. Every frame is placed with its **capture-time** pose. |
| Planning + navigation | `planning.py`, `navigation.py` | A* with clearance costs and shortcuts that never get closer to obstacles than the searched path; tight-passage mode for doorways; replanning; stall watchdog; frontier selection by information gain per second. |
| Estimation | `estimation.py` | Odometry + GNSS: anchor when GNSS is good, freeze the correction when it's lost, slew-limited re-acquisition so the estimate never jumps. |
| Victim detection + tracking | `perception_sar.py` | Classical thermal person detector (temperature band + expected size, rejects hotter objects); depth or ground-plane geolocation; tracker that confirms only from several viewpoints or both sensors. |
| Mission | `bt.py`, `sar_mission.py` | Behaviour tree and monitors (battery return-to-home with energy-to-home + reserve, datalink loss, faults, operator, time budget); breadcrumb retrace and safe landing spot on return. |
| Ground station | `gcs.py` | Operator commands over a link that can drop; detections feed; self-contained HTML replay page. |
| Flight backends | `flight_interface.py`, `flight_interface_mujoco.py`, `sim/` | NumPy rigid-body simulator with a firmware stand-in; MuJoCo simulator with motor lag, drag, contacts, battery model and ray-cast sensors; test worlds (buildings, obstacle courses, open fields). |
| PX4 bridge | `frames.py`, `px4_bridge.py`, `ros2_ws/` | ENU/FLU ↔ NED/FRD conversions, `OffboardControlMode` / `VehicleRatesSetpoint` / `VehicleCommand` construction, odometry parsing; rclpy node and launch file. |

## 6. Running it

Python ≥ 3.10. MuJoCo is optional (only needed for the `--backend mujoco` runs and Phases 3–4).

```bash
python -m venv --system-site-packages .venv      # system site packages: reuse an installed MuJoCo
.venv/Scripts/python -m pip install -e .[dev]    # Linux/macOS: .venv/bin/python
.venv/Scripts/python -m pytest -q                # 75 tests, about 3 min
```

| Command | What it shows | Wall time (8 cores) |
| --- | --- | --- |
| `python experiments/two_drone_trial.py` | Phase-1 gate: discover, onboard, fly, robustness | ~1 min |
| `python experiments/two_drone_trial.py --backend mujoco` | the same on MuJoCo | ~1 min |
| `python experiments/random_airframes.py [--backend mujoco]` | random quads / hexes / octos | ~2 min |
| `python3 experiments/random_airframes.py --backend px4 --n 8` (WSL / ROS 2) | the same airframes on PX4 SITL + Gazebo, one at a time | ~30 min |
| `python experiments/phase3_navigation.py` | obstacle courses, fog, exploration, GNSS handover | ~2 min |
| `python experiments/sar_scenarios.py` | mock SAR missions, injected faults, detector evaluation | ~6 min |
| `python experiments/export_site_data.py` | re-flies obstacle course 0 and refreshes the website's flight data | ~1 min |
| `python experiments/export_trials.py` | bundles the trial traces of all three simulators for the website | seconds |
| `python experiments/watch_mujoco.py [--scene course\|building\|field] [--speed 4] [--record out.mp4]` | **watch it fly**: live MuJoCo 3-D viewer and/or an MP4 with the flown path, confirmed victims and a status overlay (`pip install -e .[video]` for MP4) | real time ÷ speed |

Every script writes a Markdown report (and plots) to [`results/`](results).

**PX4 / ROS 2 (Ubuntu 24.04, e.g. a WSL 2 `Ubuntu-24.04` distro):** `bash scripts/setup_dev.sh`
installs ROS 2 Jazzy, PX4 v1.17.0 (simulation toolchain), Gazebo Harmonic and the XRCE-DDS agent
(it prints every privileged command and asks first; `--yes` skips the prompts), and builds `ros2_ws`
and PX4 SITL, and installs the trial's Gazebo models, wind world and airframes
(`scripts/px4_sitl_assets.py`). Then `make sitl-hover` runs the CTBR hover test and `make trial-px4`
the full two-drone trial (about 20 min, a fresh headless SITL per flight); `experiments/px4_diag.py [b | rand:IDX] [PARAM=VALUE ...]` flies one onboarding alone (drone B or a random airframe), with optional PX4 parameter overrides, for tuning (about 3 min). Notes from the first install: on networks with broken IPv6 the script switches apt/curl
to IPv4; PX4's Python requirements must keep Ubuntu's numpy 1.26 (install with a `PIP_CONSTRAINT`
file containing `numpy==1.26.4` and `pandas<3`) so ROS's Python stays intact.

## 7. Changes made to the plan while building, and why

The plan's specs are treated as contracts; every change is recorded in `BUILD_PLAN.md` with its
reason. The important ones:

- **Second-order rate fit instead of first-order.** The firmware's rate loop is second order; a
  first-order + delay fit pushed the lag into the delay and over-estimated latency by 20–44 ms
  (failing the 15 ms criterion). The second-order fit gets latency within a few ms.
- **Faster vertical gain** (`k_att/1.5` instead of `k_att/4`). Vertical acceleration acts through
  thrust directly, with no attitude loop in between. With the original gain, task 1.3's own hover
  test failed (Drone A still 2 m off after 5 s); with the new one it's 0.018 m.
- **Acceleration lead.** The drone lags commanded acceleration by latency + rate lag + attitude lag,
  which overshot cruise speed by ~40 %. The feed-forward is now applied that much earlier (~2 %
  overshoot).
- **Capture-time poses for sensor frames.** Using the pose when a frame *arrived* smeared walls by
  0.2–0.25 m at speed and closed doorways on the map.
- **Planning clearance and tight-passage mode.** Normal planning keeps `radius + 0.3 m`; a slow
  (1 m/s) tight mode is used only when no other path exists, e.g. doorways.
- **Victim confirmation.** Candidates need two hits before a detour; confirmed tracks near each other
  are merged; RGB geolocation is cross-checked against depth.

## 8. Limitations and next steps

**Limitations (be aware of these before relying on any number above):**

- Everything is simulation. The Phase 3–4 gates ran on MuJoCo. On PX4 SITL + Gazebo the two-drone trial
  passes (5 / 5), but the SAR missions have not been flown on PX4 yet. The onboarding climb-pulse
  cross-check reads hover thrust about 9 % high on PX4 (a warning, not a gate).
- Simulated drifting odometry stands in for real VIO / LIO.
- RGB detections come from an emulator; a trained detector (e.g. YOLO on HERIDAL / SeaDronesSee,
  licences permitting) is still needed.
- Tightest obstacle margin: three of the 20 courses came within 2–3 cm of the drone's radius
  (closest approaches 0.21, 0.22, 0.21 m vs a 0.19 m radius) without contact.
- One victim missed (building 4) and one false positive (open field 2) out of 40 victims.

**Next steps:**

1. Finish Phase 2 on PX4: make the control loop ride through odometry gaps (predict the state
   forward when PX4's odometry is late), re-run the random airframes, then bring up the full SAR
   stack with the launch file.
2. Train and export the RGB / thermal detector (ONNX / TensorRT) and swap it in for the emulator.
3. Replace simulated odometry with OpenVINS / FAST-LIO2.
4. Add planning headroom (larger margin or jerk-limited replanning) for the tight courses.
5. Hardware: bench tests, tethered hover, then the onboarding flight on a real airframe with a safety pilot.

## 9. Repository layout

```
sar_autonomy/            core autonomy, ROS-free
  discovery.py           probe -> Capability Manifest, mission gating
  vehicle_model.py       Vehicle Model (what onboarding measured)
  onboarding.py          system identification flight + pre-flight fingerprint
  control.py             CTBR position controller + L1 adaptive term
  governor.py            speed limit from what the drone can sense and stop within
  assurance.py           runtime assurance (Simplex) monitor + fallback
  trajectory.py, pilot.py, missions.py
  sensors.py, perception.py, mapping.py, planning.py, navigation.py, estimation.py
  perception_sar.py, bt.py, sar_mission.py, gcs.py
  frames.py, px4_bridge.py        ENU/FLU <-> NED/FRD and PX4 message logic
  flight_interface.py             FlightInterface + NumPy-simulator backend
  flight_interface_mujoco.py      MuJoCo backend (flight control + sensors)
  sim/                   ground truth: NumPy and MuJoCo simulators, sensor models, worlds
airframes/               drone descriptors (human-written YAML)
experiments/             gate scripts; each writes a report to results/
tests/                   pytest suite (75 tests)
results/                 reports, plots, identified models, ground-station replays
docs/                    showcase website (static; open docs/index.html)
ros2_ws/src/             ROS 2 packages for PX4 (two-drone trial runs in SITL)
scripts/setup_dev.sh     Ubuntu 24.04 setup for ROS 2 + PX4 + Gazebo
scripts/px4_sitl_hover.sh  headless PX4 SITL + agent + CTBR hover test
scripts/px4_sitl_assets.py Gazebo hexacopter + payload model, wind world, PX4 airframes 4050/4051
BUILD_PLAN.md            phase-by-phase plan, specs, acceptance tests, status (§12)
CLAUDE.md                rules for Claude Code working in this repo
```
