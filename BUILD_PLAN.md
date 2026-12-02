# Build plan: hardware-agnostic autonomy stack for search-and-rescue drones

This is the complete, phase-by-phase build plan. It is written to be executed by
Claude Code on a local machine. `CLAUDE.md` says how to work through it.

---

## 0. What we are building (summary of the design)

One software stack that runs on **any multirotor drone that meets a minimum hardware
contract**. When it's put on a new airframe, it:

1. **Discovers** the hardware (flight controller, motor count/layout, sensors, compute) and
   writes a **Capability Manifest**.
2. **Measures** the airframe in an automatic onboarding flight (system identification) and
   writes a **Vehicle Model** (hover thrust, thrust-to-weight, response time, latency, drag,
   max acceleration).
3. **Adapts**: controllers, speed limits and mission plans are parameterised by the Vehicle
   Model, and an online adaptive term (L1) corrects for wind, payload and wear in flight.
4. **Degrades honestly**: it only enables the mission modes the hardware supports (indoor,
   outdoor, high speed, night), and sets top speed from what it can sense and stop within.

It then flies **autonomous indoor and outdoor search-and-rescue missions**: explore or cover
an area, detect people (RGB + thermal), confirm, geolocate, report, continue, and return
safely.

**Scope v1:** multirotors only (quad, hex, octo, coaxial). Fixed-wing/VTOL come later as
separate vehicle-class plugins.

**Minimum hardware contract**

| Item | Minimum |
| --- | --- |
| Flight controller | Runs PX4 (first) or ArduPilot (later) |
| Companion computer | ARM64/x86 Linux, ≥ 8 GB RAM; GPU/NPU (e.g. Jetson Orin) for high speed |
| Link FC ↔ companion | uXRCE-DDS (PX4) or MAVLink |
| Sensing | IMU + ≥ 1 camera; depth camera or 3D LiDAR for indoor; GNSS for outdoor |
| Thrust-to-weight | ≥ 1.5 to fly at all; ≥ 2.0 for high-speed mode |

### Architecture (5 layers + 2 adaptation services)

```
 Mission layer (behaviour tree, monitors)                 ┐
 Planning | Perception | Estimation & mapping              │  read Capability Manifest
 Adaptive control (MPC/geometric + L1) | Runtime assurance │  + Vehicle Model
 Flight interface (PX4 / ArduPilot) | Sensor plugins       ┘  ← Discovery, Onboarding
 Flight controller firmware | Sensors   (hardware)
```

The key interface: autonomy sends **collective thrust + body rates (CTBR)** to the
flight controller. The firmware's mixer handles motor geometry, so motor count/layout
disappears behind that line. Thrust is normalised so that `u_hover` (measured) means hover:

```
u_thrust = (T_cmd / (m g)) * u_hover        # in practice: u = (T_des · b3 / g) * u_hover
```

---

## 1. Machines

| Phase | Needs | Notes |
| --- | --- | --- |
| 1 – Python adaptation core | Any laptop, Python ≥ 3.10, ~2 GB free RAM | Pure numpy simulator, runs in seconds |
| 2 – ROS 2 + PX4 SITL | Ubuntu 24.04 + ROS 2 Jazzy (or 22.04 + Humble), **≥ 8 GB RAM, 16 GB recommended** | Gazebo is heavy; on a low-RAM laptop run PX4 SITL headless (`HEADLESS=1`), one vehicle at a time, or use a lab desktop |
| 3 – Perception | As phase 2 + NVIDIA GPU strongly recommended | VIO/LIO + mapping + depth sim; nvblox needs NVIDIA, CPU fallback OctoMap/Voxblox |
| 4 – Detector training | GPU (lab machine or Google Colab) | Training is offline; inference runs on the companion |
| 6 – Real hardware | Pixhawk-class FC, Jetson companion, sensors, tether/net, safety pilot | |

> If the build laptop has only 4 GB RAM: Phase 1 is fine. For Phases 2–4, plan on a lab
> machine or a cloud VM; keep the laptop for code editing and Phase 1 work.

---

## 2. Final repository layout

```
sar-autonomy/
├── CLAUDE.md                     # how the agent works in this repo
├── BUILD_PLAN.md                 # this file
├── README.md
├── pyproject.toml
├── airframes/                    # Drone Descriptors (one YAML per airframe)
│   ├── drone_a.yaml
│   └── drone_b.yaml
├── sar_autonomy/                 # PHASE 1: pure-Python core (no ROS dependency)
│   ├── sim/                      # simulator + firmware stand-in (TEST HARNESS ONLY)
│   │   ├── airframe.py           # ground-truth airframes (A = small quad, B = heavy hex)
│   │   ├── dynamics.py           # 6-DoF rigid body, any rotor geometry, wind, ground
│   │   └── firmware.py           # mixer + rate loop + params + CTBR with latency
│   ├── flight_interface.py       # abstract API + SimFlightInterface
│   ├── discovery.py              # probe → Capability Manifest, degradation table
│   ├── vehicle_model.py          # Vehicle Model dataclass, defaults, save/load
│   ├── onboarding.py             # system-ID sequence → Vehicle Model, fingerprint
│   ├── control.py                # CTBR position/attitude controller + L1
│   ├── governor.py               # speed limit formula, tilt/accel limits
│   ├── assurance.py              # runtime-assurance (Simplex) monitor + fallback
│   ├── trajectory.py             # waypoint → time-parameterised trajectories
│   └── missions.py               # mission runner, course/sweep/lawnmower generators
├── experiments/
│   ├── two_drone_trial.py        # the Phase-1 gate
│   └── random_airframes.py       # N random airframes stress test
├── tests/                        # pytest
├── ros2_ws/src/                  # PHASE 2+: ROS 2 packages wrapping the core
│   ├── sar_interfaces/           # msgs: CapabilityManifest, VehicleModel, Detection, ...
│   ├── flight_interface_px4/     # PX4 backend over uXRCE-DDS (px4_msgs)
│   ├── sar_discovery/
│   ├── sar_onboarding/
│   ├── sar_control/
│   ├── sar_estimation/           # wraps OpenVINS / FAST-LIO2 / FC EKF behind one odometry
│   ├── sar_mapping/              # local ESDF + global coverage map
│   ├── sar_planning/             # exploration, coverage, local planner, governor
│   ├── sar_perception/           # RGB/thermal detection, tracking, geolocation
│   ├── sar_mission/              # behaviour tree, monitors, GCS bridge
│   └── sar_bringup/              # launch files, params, Gazebo worlds, airframe models
├── docker/                       # images for x86 dev and arm64 Jetson
└── results/                      # trial reports, plots (git-ignored except reports)
```

**Hard rule:** autonomy modules never import from `sar_autonomy/sim/` (the ground truth).
Only `SimFlightInterface` touches the simulator. A test enforces this.

---

## 3. Shared specifications (contracts every phase uses)

### 3.1 Capability Manifest (output of discovery)

Fields: `airframe_name, autopilot, frame_type, motor_count, battery_cells, sensors[]`
(each: `device_id, bus, type, driver, obstacle_range_m?, latency_s?, hfov_deg?, extrinsics?`),
`unknown_devices[], estimator, obstacle_sensor, d_sense_m, perception_latency_s,
detection_cameras[], max_tilt_deg, missions{indoor_search, outdoor_search, high_speed, night}
→ {allowed, reason}, warnings[]`.

Estimator priority: 3D LiDAR → LiDAR-inertial odometry; depth/stereo → VIO; GNSS → FC EKF;
optical flow → FC flow fusion.

### 3.2 Degradation table (mission gating)

| Mode | Requires |
| --- | --- |
| indoor_search | depth camera or 3D LiDAR |
| outdoor_search | GNSS |
| high_speed | forward obstacle sensing **and** thrust-to-weight ≥ 2.0 (known after onboarding) |
| night | thermal **and** (3D LiDAR or GNSS) |
| anything | thrust-to-weight ≥ 1.5 |

When `high_speed` is not allowed, cap cruise speed at 5 m/s (and still apply the governor).

### 3.3 Vehicle Model (output of onboarding)

| Field | Meaning | From |
| --- | --- | --- |
| `u_hover` | normalised collective thrust at hover | hover test (+ climb pulse cross-check) |
| `thrust_to_weight` | `1 / u_hover` (linear thrust model) | derived |
| `a_max_up` | max vertical accel, m/s² | `g * (0.9 / u_hover - 1)` |
| `max_tilt_rad` | `min(descriptor limit, acos(u_hover / 0.85))` | derived |
| `a_max_lat` | `0.7 * g * tan(max_tilt)` | derived |
| `tau_rate` | body-rate response time constant, s | rate doublet fit |
| `latency` | companion → FC → response delay, s | rate doublet fit |
| `drag_k` | quadratic drag per unit mass, 1/m (`a_drag = -k v|v|`) | level dash fit |
| `d_sense`, `perception_latency` | effective obstacle range and sensor delay | manifest (Phase 3: measured) |
| `mass_est` | optional, only if per-motor max thrust is known | hover + motor database |
| `envelope_v_max` | speed cap after envelope ramp | envelope ramp |
| `identified_at`, `confidence` | metadata | |

Defaults before onboarding (conservative): `u_hover 0.5, tau_rate 0.1, latency 0.1,
drag_k 0.05, max_tilt 20°`.

### 3.4 Controller gain rules (all from the Vehicle Model)

- Attitude P gain: `k_att = clip(1 / (2.5 * (tau_rate + latency)), 2, 12)` rad/s per rad.
- Position loop: `w_n = k_att / 4`, `zeta = 0.85`, `Kp = w_n²`, `Kd = 2 zeta w_n` (horizontal).
  Vertical: `w_nz = min(k_att / 1.5, 4)` rad/s, same zeta. *Changed in task 1.3:* vertical
  acceleration acts through collective thrust directly, with no attitude loop in between, so
  it can run one cascade level faster. With `k_att / 4` on all axes the default model gives a
  0.5 rad/s altitude loop, and the 1.3 acceptance test fails (Drone A still 2.0 m off after
  5 s, Drone B 0.17 m). With `k_att / 1.5`, A is 0.018 m off and B 0.003 m.
- `a_des = a_ff + Kp (p_ref - p) + Kd (v_ref - v) + drag_k v|v| - d_hat_filtered`
  then clip horizontal to `a_max_lat`, vertical to `[-0.6 g, a_max_up]`.
- Thrust vector `T = a_des + g e_z`; tilt-limit it; desired `b3 = T/|T|`; build `R_d` from
  `b3` and yaw; attitude error `e_R = ½ vee(R_dᵀR − RᵀR_d)`; rates `= −k_att e_R`
  (clip to ±4 rad/s); `u = (T·b3_actual / g) · u_hover`, clip `[0.05, 1]`.

### 3.5 L1 adaptive augmentation (velocity-level)

```
predicted accel  a_model = (u / u_hover) g b3 − g e_z − drag_k v|v|
state predictor  v̂' = a_model + d̂ − a_s (v̂ − v)          a_s = 5
adaptation       d̂' = −Γ (v̂ − v), |d̂| ≤ 0.6 g (projection)   Γ = 25
control uses     d_f = lowpass(d̂, ω_c = 3 rad/s)
```
Freeze adaptation while on the ground.

### 3.6 Speed governor

The drone must always be able to stop inside what it can currently see:

```
v t_react + v² / (2 a_brake) ≤ d_sense − d_margin
v_max = a_brake ( −t_react + sqrt(t_react² + 2 (d_sense − d_margin) / a_brake) )
t_react = latency + perception_latency + 1 / k_att
a_brake = a_max_lat,   d_margin = 1.0 m
v_max  = min(v_max, 0.8 * sqrt(g tan(max_tilt) / drag_k), envelope_v_max, 5 m/s if !high_speed)
```
Unit-test the formula against (d_sense − d_margin, a_brake, t_react): (15, 8, 0.08) → 14.9;
(8, 3, 0.20) → 6.4; (4, 5, 0.15) → 5.6 m/s.

### 3.7 Runtime assurance (Simplex)

Trip if any of: position error > `max(1.0, 0.5·d_margin + 0.1·v_max)` m for > 0.3 s; tilt >
1.3 × max_tilt; NaN in state/command; estimator unhealthy. On trip: switch to fallback
(hold current position, gains × 0.5, v_ref = 0), log the reason, mission layer decides
(resume/RTL/land). Firmware failsafes stay enabled underneath.

---

## 4. Phase 1 — Adaptation core in a Python simulator  *(done: gate passes, see §12)*

**Goal:** prove that the same code identifies and safely flies two very different drones
with no hand tuning.

**Already in the repo (tested):** `sim/airframe.py` (Drone A: 0.65 kg quad, TW 4.1,
depth camera; Drone B: 4.2 kg hex, TW 1.9, LiDAR + thermal + GNSS), `sim/dynamics.py`,
`sim/firmware.py` (pseudo-inverse mixer with attitude-priority desaturation, rate loop,
latency queue, MAVLink-like params), `flight_interface.py`, `discovery.py` (driver
registry, manifest, degradation table), `airframes/*.yaml`. Smoke test: both drones hold
hover open-loop at `u_hover`; discovery gives A = VIO, indoor only; B = LIO, all modes
(before thrust-to-weight gating).

| # | Task | Acceptance |
| --- | --- | --- |
| 1.1 | `vehicle_model.py`: dataclass per §3.3, defaults, derived fields, YAML save/load | round-trip test |
| 1.2 | `governor.py`: §3.6 | the three reference values within 0.1 m/s |
| 1.3 | `control.py`: §3.4 + §3.5; `use_l1` flag; also an "attitude mode" helper (desired tilt + altitude hold) for onboarding | hover-hold test on A and B with *default* model + L1: altitude error < 0.1 m after 5 s |
| 1.4 | `assurance.py`: §3.7 | injected NaN / big error trips and fallback holds |
| 1.5 | `onboarding.py` sequence: (a) ground checks: calibration params, `MOT_COUNT` vs descriptor; (b) liftoff ramp: raise collective 0.25/s, level attitude, liftoff when z > 5 cm → first `u_hover` guess; (c) climb to 1.5 m and hover 6 s (default model + L1) → `u_hover` = mean(u·R33) over last 3 s; (d) rate doublets ±1 rad/s, 0.25 s each, roll and pitch → fit first-order + delay `y = A(1 − e^{−(t−d)/τ})` by grid search over d and τ → `tau_rate`, `latency`; (e) climb pulse at `u = min(0.85, 1.6 u_hover)` for 0.3 s → cross-check `u_hover = u g / (a + g)`; (f) level dash at 15° tilt for 2.5 s → least squares `g tanθ − a_x = k v|v|` → `drag_k`; (g) envelope ramp: straight out-and-back at 30/60/80 % of governor v_max, accept if max error < 0.5 m, else cap; (h) fingerprint: 5 s hover, compare `u_hover` to stored, > 8 % mismatch → re-run (c)–(e) | identified vs truth: `u_hover` and thrust-to-weight within 5 %, latency within 15 ms, `tau_rate` within 30 % of the rate loop's effective constant, drag within 30 % |
| 1.6 | `trajectory.py`: straight segments with trapezoidal velocity profiles (stop at corners), sample `(p, v, a)` at time t | profile never exceeds v_max/a_max |
| 1.7 | `missions.py`: runner at 100 Hz (state → ref → controller → assurance → `send_ctbr` → step) with logging; generators: common rectangle 20 × 8 m ×2 laps; indoor corridor sweep (corridor half-width 1.0 m); outdoor lawnmower 120 × 60 m at 30 m altitude with track spacing `0.8 · 2h tan(hfov/2)` from the thermal camera | runs on both drones |
| 1.8 | `experiments/two_drone_trial.py`: for A and B: discover → onboard → re-gate missions with measured TW → governor → common course + own mission (A indoor sweep, B lawnmower with 4 m/s wind + gusts) → robustness: B with an unannounced +0.6 kg payload (fingerprint must catch it) and L1 on vs off in wind → write `results/trial_report.md` + plots (path, speed vs v_max, tracking error) | report generated |
| 1.9 | `experiments/random_airframes.py`: 20 random quads/hexes/octos (mass, arm, motor constants, latency, drag randomised; TW ∈ [1.6, 5]) → onboarding + common course | success rate printed; target ≥ 90 % |
| 1.10 | tests: mixer reproduces requested wrench for quad/hex/octo; governor; discovery gating; fit recovers known τ and d on synthetic data; "no sim import" rule; end-to-end onboarding on A and B | `pytest` green |

**Phase-1 gate (the two-drone trial):**
1. Discovery gives the correct manifest for both drones with no manual edits.
2. Identified `u_hover`/thrust-to-weight within 5 % of the simulator's truth.
3. Both fly the common course and their own mission with zero runtime-assurance trips,
   corridor never left (A), and peak speed ≤ predicted `v_max` (and close to it where the
   segment is long enough).
4. Fingerprint detects the payload change; L1 reduces tracking error in wind vs no L1.
5. Results logged side by side.

Expected sanity values: A `u_hover ≈ 0.245`, TW ≈ 4.1, high_speed allowed;
B `u_hover ≈ 0.528`, TW ≈ 1.9, high_speed gated off (TW < 2) so B cruises ≤ 5 m/s.

**Changes made while building 1.5 (and why):**
- *Rate fit is second order + delay, not first order.* The firmware's rate loop closes
  around the motor lag, so the body-rate response is second order (damping about 0.7). A
  first-order + delay fit pushes that lag into the delay term: it gave 50 ms latency for A
  (truth 30) and 104 ms for B (truth 60), failing the 15 ms criterion. The second-order fit
  grid-searches delay `d`, `w_n` and damping, and reports `tau_rate = 2 zeta / w_n` (the
  first-order equivalent, equal to 1 / rate-loop bandwidth). Result: A 32.5 ms, B 63.8 ms;
  `tau_rate` within 1 %. The first-order fit is still computed and logged for comparison.
- *Acceleration lead.* With trapezoidal profiles the drone lags the commanded acceleration
  by `latency + tau_rate + 1/k_att`, which overshot cruise speed by about 40 %. The
  trajectory follower now applies the acceleration feed-forward that much earlier than the
  matching position/velocity reference (rest-start trajectories only). Overshoot is now about 2 %.
- *Planning acceleration* is `0.5 · a_max_lat`, leaving half for feedback and disturbances.
- *Catch after liftoff* (brake the liftoff climb before the climb trajectory), *brake and
  return* after each manoeuvre, and *abort onboarding* if runtime assurance trips.
- *Bumpless model switch:* when `u_hover` changes, the L1 estimate is shifted so the
  predicted acceleration stays continuous (only once L1 has adapted for ≥ 1 s in flight).

---

## 5. Phase 2 — ROS 2 + PX4 SITL + Gazebo, still two drones

**Goal:** the same core logic, unchanged, flying PX4 in simulation.

| # | Task | Acceptance |
| --- | --- | --- |
| 2.1 | `scripts/setup_dev.sh`: ROS 2 Jazzy (Ubuntu 24.04), PX4-Autopilot (pinned release tag), Gazebo version PX4 expects, Micro XRCE-DDS Agent, `px4_msgs` matching the PX4 tag, Python deps. Idempotent; prints what it will `sudo apt install` first | `make px4-sitl` starts a vehicle; `ros2 topic list` shows `/fmu/out/*` |
| 2.2 | `sar_interfaces` msgs: `CapabilityManifest`, `VehicleModel`, `Detection`, `MissionStatus` | builds |
| 2.3 | `flight_interface_px4`: implements `FlightInterface` with px4_msgs — publish `OffboardControlMode` (body_rate=true) + `VehicleRatesSetpoint` (roll/pitch/yaw rates + normalised thrust, PX4 FRD/NED conventions!) at ≥ 50 Hz, `VehicleCommand` for arm/offboard mode, subscribe `VehicleOdometry`, `VehicleStatus`, `SensorCombined`; params via PX4 param services/MAVLink | arm, offboard, hover with CTBR |
| 2.4 | Frame conversion layer: core uses ENU/FLU; PX4 uses NED/FRD. One tested module does all conversions | round-trip tests |
| 2.5 | ROS 2 nodes wrapping `discovery`, `onboarding`, `control`, `governor`, `assurance`, `missions` (thin wrappers, logic stays in `sar_autonomy`) | launch file brings up the stack |
| 2.6 | Two Gazebo airframes: PX4's stock X500 quad, plus a second, clearly different airframe (heavier hexacopter: copy the X500 model, 6 rotors, larger mass/inertia/props, matching PX4 control-allocation params `CA_ROTOR*`). Check PX4's model list first in case a suitable hex already exists | both take off in SITL |
| 2.7 | Two-drone trial in SITL (same criteria as Phase 1; truth for u_hover from model mass/motor constants) | report in `results/` |
| 2.8 | Random-airframe CI in SITL (fewer, e.g. 5 per run, headless) | success rate tracked |
| 2.9 | ArduPilot backend (MAVLink/MAVROS) — optional this phase | same trial passes |

---

## 6. Phase 3 — Perception, estimation, mapping, high-speed planning

| # | Task | Acceptance |
| --- | --- | --- |
| 3.1 | Sensor plugins in Gazebo: depth camera on airframe A, 3D LiDAR + thermal-like camera + GNSS on B | topics publish with correct TF |
| 3.2 | `sar_estimation`: wrap OpenVINS (VIO) and FAST-LIO2 (ROS 2 port) behind one `nav_msgs/Odometry`; feed to PX4 via `VehicleVisualOdometry`; estimator chosen from the manifest | hover + course with GNSS disabled indoors |
| 3.3 | Indoor/outdoor handover: fuse GNSS when quality OK, anchor map frame, no jump on loss | walk-through-doorway test |
| 3.4 | `sar_mapping`: local ESDF (nvblox with NVIDIA GPU, else Voxblox/OctoMap) + global coverage grid | map visible in RViz |
| 3.5 | Measure `d_sense` live (valid-depth ratio vs range) and perception latency; update governor online | v_max drops in fog/clutter test |
| 3.6 | `sar_planning` local planner: gradient-based trajectory optimisation on ESDF (EGO-Planner-style, port or reimplement) with motion-primitive fallback; perception-aware yaw | obstacle courses at governor speed, zero collisions over 20 runs |
| 3.7 | Exploration (frontier, info gain per second) indoors; coverage outdoors | explores test building |

---

## 7. Phase 4 — Search-and-rescue mission layer

| # | Task | Acceptance |
| --- | --- | --- |
| 4.1 | Detector: YOLO-family (e.g. Ultralytics) fine-tuned on aerial person datasets (e.g. HERIDAL, SeaDronesSee; **check each dataset's licence**) + own data; RGB and thermal heads; export TensorRT/ONNX sized per compute tier | mAP reported on held-out set |
| 4.2 | Tracking + multi-frame confirmation; geolocation via depth or ground plane | position error < 2 m in sim |
| 4.3 | `sar_mission` behaviour tree (BehaviorTree.CPP v4 + BehaviorTree.ROS2, or py_trees): pre-flight fingerprint → transit → search (indoor exploration / outdoor coverage over a probability map) → candidate → re-observe from 2nd viewpoint/sensor → confirm → report → resume | runs in Gazebo |
| 4.4 | Monitors: battery RTH (energy to home + reserve), datalink loss (continue N min, then return), estimator/RA fault (slow, hold, land), operator override | each injected in sim |
| 4.5 | Ground station: map, detections feed (crop + position + confidence), pause/go-to/RTL/land (simple web UI or QGroundControl + custom panel) | operator can run a mission |
| 4.6 | Mock SAR scenarios in Gazebo: building with placed person models; open field with heated targets | finds ≥ 90 % of targets, zero collisions |

---

## 8. Phase 5 — Learned adaptation (optional) and hardening

- Train a policy in simulation with domain randomisation over mass, inertia, motor
  constants, latency (e.g. Isaac Sim/Isaac Lab or a vectorised version of the Phase-1 sim),
  plus an adaptation module that infers hidden parameters from the last ~1 s of
  state/action history (Rapid-Motor-Adaptation idea).
- It runs **beside** MPC/geometric + L1, never alone; runtime assurance always on.
- Gate: beats L1 baseline on random airframes without more RA trips.

## 9. Phase 6 — Real hardware

Test ladder: SITL → HITL (real FC, simulated world) → tethered/netted hover → indoor flight
cage → open field → mock SAR. Each step must pass on **two different airframes** before the
next. Safety pilot with override always; hardware kill switch; check DGCA drone rules and
airspace zones before outdoor flights. Every field failure becomes a replayable regression
test (ROS bags + PX4 ulog).

---

## 10. Engineering conventions

- Python ≥ 3.10, numpy; type hints; `ruff` + `pytest`. C++ only where performance needs it.
- Core logic in `sar_autonomy` stays ROS-free so Phase-1 tests keep running forever.
- Every module gets unit tests; every phase gets one end-to-end experiment script whose
  output report goes to `results/`.
- Small commits per task (`1.3: controller + L1`), never commit large logs/bags.
- Units SI everywhere; frames documented at the top of each file (core = ENU/FLU).

## 11. Copy-paste prompts for Claude Code

1. *"Read CLAUDE.md and BUILD_PLAN.md. Run the existing tests/smoke check, then implement
   Phase 1 tasks 1.1–1.4 with tests. Stop and show me results."*
2. *"Implement Phase 1 tasks 1.5–1.7 (onboarding, trajectories, missions) with tests. Report
   identified vs true values for both drones."*
3. *"Implement 1.8–1.10, run the two-drone trial and random-airframe test, and show me
   results/trial_report.md. Tell me which gate criteria pass or fail."*
4. *"Start Phase 2: write scripts/setup_dev.sh (show me the apt commands before running
   anything with sudo), then task 2.3 and 2.4."* … continue task by task.

---

## 12. Status and deviations on the development machine (2026-12-02)

The development machine is Windows 11 with 8 cores, no NVIDIA GPU, and MuJoCo 4 installed.
PX4 SITL, Gazebo and ROS 2 need Ubuntu, so Phases 2–4 were first built and gated on **MuJoCo** as
the second simulator. The PX4 toolchain was then installed in a WSL 2 `Ubuntu-24.04` distro
(ROS 2 Jazzy, PX4 v1.17.0, Gazebo Harmonic 8.15, Micro XRCE-DDS Agent 2.4.3); the CTBR bridge
and then the full two-drone trial were flown on PX4 SITL. The core is unchanged
between simulators: only the backend behind `FlightInterface` differs.

| Task | How it was done here | Evidence |
| --- | --- | --- |
| 1.1–1.10 | as specified (deviations in §3.4 and under §4) | `results/trial_report.md`, `results/random_airframes.md` |
| 2.1 | `scripts/setup_dev.sh` run in WSL 2 Ubuntu-24.04. **PX4 pinned to v1.17.0, not v1.15**: v1.15's `Tools/setup/ubuntu.sh` does not support 24.04 (Gazebo Classic 11, `pip --user`); v1.17 targets 24.04 + Gazebo Harmonic. PX4 Python deps installed with Ubuntu's numpy kept (`numpy==1.26.4`, `pandas<3` constraint); apt/curl forced to IPv4 on a network with broken IPv6 | `scripts/setup_dev.sh` |
| 2.2 | `ros2_ws/src/sar_interfaces` built (colcon, with `px4_msgs` release/1.17) | — |
| 2.3 | PX4 v1.17 SITL (Gazebo x500, headless): arm, offboard, climb 2.00 m, hover 0.02–0.04 m from target, land, disarm through the CTBR bridge. Changes: versioned topic names (`/fmu/out/vehicle_status_v1` since PX4 1.16, derived from `MESSAGE_VERSION`); `disarm()` keeps idle thrust and retries until PX4's land detector allows it | `scripts/px4_sitl_hover.sh`, `tests/test_px4_bridge.py` |
| 2.4 | `sar_autonomy/frames.py`, round-trip tests | `tests/test_frames.py` |
| 2.5 | one thin node (`sar_autonomy_node`) + launch file; built, **not yet run** on PX4 | — |
| 2.6 | Gazebo airframes generated by `scripts/px4_sitl_assets.py` (no hex ships with PX4 v1.17 for Gazebo Harmonic): drone A = PX4's `x500_vision` with GNSS off, EKF2 fusing Gazebo odometry as external vision (stand-in for VIO) and the magnetometer off (no GNSS, so PX4 cannot correct the declination); drone B = `sar_hex`, derived from x500_base (4.2 kg, 6 × 13 N rotors, slower motors, wind-enabled) + `sar_hex_payload` (+0.6 kg); world `sar_wind` (4 m/s + gusts, WindEffects). Airframes 4050/4051 set THR_MDL_FAC=1 and a 0 rad/s ESC minimum so thrust is linear in the command (the model onboarding identifies), plus NAV_DLL_ACT=0, COM_RC_IN_MODE=4 | `scripts/px4_sitl_assets.py` |
| 2.7 | Trial on PX4 SITL via ROS 2 / uXRCE-DDS, a fresh PX4 + Gazebo per flight (`experiments/px4_sitl.py`, `--backend px4`); truth = SDF mass/rotor constants and Gazebo `base_link` pose. **5 / 5 criteria**; hover thrust within 0.1 % on both drones, envelope max error 0.17 m (A) / 0.13 m (B), peaks 4.78–4.89 m/s under 5.0. The first runs passed 3 / 5 (drone B's envelope step tracked 0.59 m and it capped itself at 1.5 m/s); fixed in the hex airframe with `EKF2_GPS_DELAY 0` (Gazebo's GNSS has no latency; PX4's 110 ms default put the estimate 0.12 s ahead of truth) and roll/pitch rate gains P 0.25 / I 0.3 / D 0.005 (identified rate time constant 79 → 46 ms). Changes PX4 forced: identification fits run in a worker process while the pilot holds (a ~1 s pause made PX4 leave offboard); `wait_next_cycle` paces on odometry time on a 10 ms grid; `arm()` retries until PX4 confirms armed + offboard | `results/trial_report_px4.md`, `tests/test_realtime_fit.py`, `experiments/px4_diag.py` |
| 2.6–2.8 (MuJoCo) | MuJoCo backend (`sim/mujoco_sim.py`): independent integrator, contacts, filter-actuator motor lag; Drone A + Drone B; two-drone trial and random airframes on it | `results/trial_report_mujoco.md`, `results/random_airframes_mujoco.md` |
| 2.8 (PX4) | Random airframes on PX4 SITL + Gazebo: each seed-0 airframe becomes a generated Gazebo model + PX4 airframe (`px4_sitl.px4_random`; rate gains = x500 defaults scaled by control authority, rotor drag scaled to the x500's per kg). 6 / 8 passed; the two envelope caps pass when flown alone and trace to uneven PX4 odometry delivery over uXRCE-DDS (occasional 0.13–0.24 s gaps). Fixed on the way: the fit worker now starts on the ground (spawning it in flight blocked the loop 0.25 s). Next: predict the state across odometry gaps | `results/random_airframes_px4.md`, `experiments/px4_diag.py` |
| 2.9 | not done (optional) | — |
| 3.1 | ray-cast sensor models against the MuJoCo world: depth camera, 3-D LiDAR, thermal camera, GNSS, drifting odometry (`sim/mujoco_sensors.py`) | `tests/test_mujoco.py` |
| 3.2–3.3 | OpenVINS / FAST-LIO2 cannot run here: the simulator's drifting odometry stands in for them; `estimation.py` fuses it with GNSS (anchor, freeze on loss, slew-limited re-acquisition) | `results/phase3_report.md` §4 |
| 3.4 | 2-D occupancy grid of the flight band + ESDF (CPU fallback; nvblox needs NVIDIA) | `mapping.py` |
| 3.5 | live d_sense: attenuation-model fit to floor returns (fog) + free distance ahead (clutter) | `results/phase3_report.md` §2 |
| 3.6 | A* + clearance-preserving shortcuts + replanning instead of an EGO-Planner port; the governor slows the trajectory clock | `results/phase3_report.md` §1 |
| 3.7 | frontier exploration (information gain per second of flight) | `results/phase3_report.md` §3 |
| 4.1 | no GPU and no labelled dataset: a classical thermal person detector (temperature band + size check) evaluated on simulated frames; RGB detections come from an emulator with a detector-like error model, to be replaced by a trained ONNX/TensorRT model | `results/sar_report.md` |
| 4.2–4.6 | tracking + multi-view confirmation, depth / ground-plane geolocation, behaviour tree, monitors, ground station (Python API + HTML replay), mock SAR scenarios | `results/sar_report.md`, `results/gcs_*.html` |
| 5 | not done (optional): needs GPU training; the L1 baseline already succeeds on 100 % of random airframes | — |
| 6 | needs hardware | — |

**Spec changes while building Phases 2–4 (and why):**
- Sensor frames are placed with the pose at their *capture* time. Using the pose at arrival
  time smeared walls by 0.2–0.25 m at speed (50 ms latency) and closed doorways on the map.
- The speed limiter on achieved speed (`Reference.v_limit`) runs only in missions; during
  onboarding it fought the post-dash brake profile.
- Planning clearance: blocked below `radius + 0.3 m`; a tight-passage mode (`radius + 0.12 m +
  half a map cell`, 1 m/s) is used only when no path exists otherwise; shortcuts never come
  closer to obstacles than the searched path did.
- Known limitation: in 2 of 20 obstacle courses the closest approach was 0.21 m from the
  drone's centre (radius 0.19 m): collision-free but tight. A larger planning margin or
  jerk-limited replanning would add headroom.
