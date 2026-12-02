# Two-drone trial report (PX4 v1.17 SITL + Gazebo Harmonic)

Same code on two very different airframes; no hand tuning. Truth values come from the
simulator and are used only for scoring.

On PX4 the autonomy reaches the vehicle only through ROS 2 / uXRCE-DDS (CTBR setpoints out,
odometry and status in). Truth = the Gazebo model's SDF parameters (mass, rotor constants) and
its ground-truth pose; latency, rate-loop time constant and drag are not model parameters
in Gazebo, so they are identified only (n/a in the truth column). Each flight starts a fresh
PX4 + Gazebo instance with the vehicle on the ground.

Wall time: 19.7 min.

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
| u_hover | 0.5919 | 0.5916 | +0.0 % | 0.5277 | 0.5272 | +0.1 % |
| thrust-to-weight | 1.689 | 1.690 | -0.0 % | 1.895 | 1.897 | -0.1 % |
| latency (ms) | 26.3 | n/a | n/a | 37.5 | n/a | n/a |
| tau_rate (ms) | 66.0 | n/a | n/a | 45.5 | n/a | n/a |
| drag_k (1/m) | 0.0591 | n/a | n/a | 0.0431 | n/a | n/a |
| u_hover, climb-pulse cross-check | 0.6472 | 0.5916 | +9.4 % | 0.5746 | 0.5272 | +9.0 % |

Derived limits and envelope ramp:

| | Drone A | Drone B |
| --- | --- | --- |
| onboarding accepted | yes | yes |
| max tilt | 45.0 deg | 30.0 deg |
| a_max_lat | 6.87 m/s^2 | 3.96 m/s^2 |
| high_speed mode | gated off (TW < 2) | gated off (TW < 2) |
| governor v_max | 5.00 m/s (mode cap) | 5.00 m/s (mode cap) |
| envelope 30/60/80 % max error | 0.15 m / 0.15 m / 0.17 m | 0.11 m / 0.11 m / 0.13 m |
| onboarding flight time | 90 s | 102 s |

## 3. Missions

| Drone | Mission | Completed | RA trips | v_max (m/s) | Peak speed, truth (m/s) | Max / RMS tracking error (m) | Corridor max deviation (m) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| drone_a_x500_vio | common course | yes | 0 | 5.00 | 4.82 | 0.21 / 0.105 |  |
| drone_a_x500_vio | indoor corridor sweep | yes | 0 | 5.00 | 4.85 | 0.20 / 0.102 | 0.12 (limit 1.0) |
| drone_b_sar_hex | common course | yes | 0 | 5.00 | 4.78 | 0.36 / 0.110 |  |
| drone_b_sar_hex | outdoor lawnmower (wind) | yes | 0 | 5.00 | 4.89 | 0.25 / 0.075 |  |

![drone_a_x500_vio common course](mission_px4_0_0.png)
![drone_a_x500_vio indoor corridor sweep](mission_px4_0_1.png)
![drone_b_sar_hex common course](mission_px4_1_0.png)
![drone_b_sar_hex outdoor lawnmower (wind)](mission_px4_1_1.png)

Lawnmower track spacing (0.8 x thermal swath at 30 m): 22.4 m.

## 4. Robustness (Drone B)

| Test | Result |
| --- | --- |
| Fingerprint, same airframe | u_hover 0.5277 vs stored 0.5277 (0.0%) -> pass |
| Fingerprint, unannounced +0.6 kg | u_hover 0.6025 vs stored 0.5277 (14.2%) -> mismatch: re-identified; new u_hover 0.6026 vs true 0.6026 (-0.0 %) |
| common course, wind, L1 on | RMS 0.123 m, max 0.37 m, trips: none |
| common course, wind, L1 off | RMS 0.288 m, max 0.54 m, trips: none |

![L1 on vs off](l1_wind_px4.png)

