# Two-drone trial report (MuJoCo physics backend)

Same code on two very different airframes; no hand tuning. Truth values come from the
simulator and are used only for scoring.

Wall time: 0.9 min.

## Gate

| Criterion | Result |
| --- | --- |
| 1. Discovery gives the correct manifest with no manual edits | PASS |
| 2. Onboarding accepted; u_hover and thrust-to-weight within 5 % of truth | PASS |
| 3. Zero RA trips, corridor never left (A), peak speed <= v_max | PASS |
| 4. Fingerprint catches the payload; L1 reduces tracking error in wind | PASS |
| 5. Results logged side by side | PASS |

## 1. Discovery (Capability Manifest)

| | Drone A | Drone B |
| --- | --- | --- |
| Frame / motors | quad_x / 4 | hex_x / 6 |
| Estimator | visual_inertial_odometry | lidar_inertial_odometry |
| Obstacle sensor, d_sense | realsense_d4xx, 5 m | livox_mid360, 20 m |
| Detection cameras | rgb_camera, rgb_camera | thermal, rgb_camera |
| Missions before onboarding | indoor_search, high_speed | indoor_search, outdoor_search, high_speed, night |
| Manifest check | correct | correct |

## 2. Onboarding: identified vs truth

| Parameter | A identified | A truth | A error | B identified | B truth | B error |
| --- | --- | --- | --- | --- | --- | --- |
| u_hover | 0.2453 | 0.2453 | +0.0 % | 0.5285 | 0.5282 | +0.0 % |
| thrust-to-weight | 4.076 | 4.077 | -0.0 % | 1.892 | 1.893 | -0.0 % |
| latency (ms) | 35.0 | 30 | +5.0 ms | 63.8 | 60 | +3.8 ms |
| tau_rate (ms) | 37.3 | 39 (rate loop) | -4.9 % | 97.8 | 98 (rate loop) | -0.2 % |
| drag_k (1/m) | 0.0121 | 0.0123 | -1.6 % | 0.0135 | 0.0143 | -5.7 % |
| u_hover, climb-pulse cross-check | 0.2455 | 0.2453 | +0.1 % | 0.5300 | 0.5282 | +0.3 % |

Derived limits and envelope ramp:

| | Drone A | Drone B |
| --- | --- | --- |
| onboarding accepted | yes | yes |
| max tilt | 45.0 deg | 30.0 deg |
| a_max_lat | 6.87 m/s^2 | 3.96 m/s^2 |
| high_speed mode | allowed | gated off (TW < 2) |
| governor v_max | 5.81 m/s (stopping distance) | 5.00 m/s (mode cap) |
| envelope 30/60/80 % max error | 0.10 m / 0.12 m / 0.12 m | 0.31 m / 0.40 m / 0.44 m |
| onboarding flight time | 85 s | 100 s |

## 3. Missions

| Drone | Mission | Completed | RA trips | v_max (m/s) | Peak speed, truth (m/s) | Max / RMS tracking error (m) | Corridor max deviation (m) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| drone_a_small_quad | common course | yes | 0 | 5.81 | 5.61 | 0.20 / 0.079 |  |
| drone_a_small_quad | indoor corridor sweep | yes | 0 | 5.81 | 5.61 | 0.19 / 0.073 | 0.12 (limit 1.0) |
| drone_b_heavy_hex | common course | yes | 0 | 5.00 | 4.74 | 0.50 / 0.299 |  |
| drone_b_heavy_hex | outdoor lawnmower (wind) | yes | 0 | 5.00 | 4.93 | 0.60 / 0.243 |  |

![drone_a_small_quad common course](mission_mujoco_0_0.png)
![drone_a_small_quad indoor corridor sweep](mission_mujoco_0_1.png)
![drone_b_heavy_hex common course](mission_mujoco_1_0.png)
![drone_b_heavy_hex outdoor lawnmower (wind)](mission_mujoco_1_1.png)

Lawnmower track spacing (0.8 x thermal swath at 30 m): 22.4 m.

## 4. Robustness (Drone B)

| Test | Result |
| --- | --- |
| Fingerprint, same airframe | u_hover 0.5285 vs stored 0.5285 (0.0%) -> pass |
| Fingerprint, unannounced +0.6 kg | u_hover 0.6040 vs stored 0.5285 (14.3%) -> mismatch: re-identified; new u_hover 0.6036 vs true 0.6037 (-0.0 %) |
| common course, wind, L1 on | RMS 0.400 m, max 0.80 m, trips: none |
| common course, wind, L1 off | RMS 0.510 m, max 1.13 m, trips: position error 1.14 m > 1.00 m for > 0.3 s |

![L1 on vs off](l1_wind_mujoco.png)

