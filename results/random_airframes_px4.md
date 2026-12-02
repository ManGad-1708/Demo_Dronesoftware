# Random-airframe stress test (px4 backend)

8 random airframes (seed 0); same code, no tuning. Wall time 31.0 min.

PX4 v1.17 SITL + Gazebo Harmonic: each airframe is a generated Gazebo model (mass, inertia, rotor layout, rotor thrust, motor lag) with a PX4 airframe whose rate gains are PX4's x500 defaults scaled by control authority (`scripts/px4_sitl_assets.py:rate_gains`). Airframes with GNSS fly on PX4's GNSS + EKF2; the others on model odometry fused as external vision. Latency, rate-loop time constant and drag are not Gazebo model parameters, so their truth is n/a.

**Success rate: 6/8 = 75%** (target >= 90 %)

| Airframe | Motors | Mass (kg) | TW | Obstacle sensor | u_hover error | Latency id / true (ms) | tau id / true (ms) | drag id / true | v_max (m/s) | Peak speed, truth (m/s) | Course max err (m) | Result |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| rand00_octo_x_0.90kg | 8 | 0.90 | 4.37 | zed | +0.0% | 32 / n/a | 43 / n/a | 0.0611 / n/a | 7.50 | 7.14 | 0.23 | pass |
| rand01_hex_x_6.90kg | 6 | 6.90 | 2.66 | zed | +0.0% | 38 / n/a | 66 / n/a | 0.0597 / n/a | 6.17 | 5.83 | 0.23 | pass |
| rand02_octo_x_0.98kg | 8 | 0.98 | 3.64 | oak_d | -0.0% | 39 / n/a | 37 / n/a | 0.0597 / n/a | 3.41 | n/a | nan | envelope capped at 3.41 m/s |
| rand03_octo_x_0.81kg | 8 | 0.81 | 1.92 | realsense_d4xx | +0.1% | 28 / n/a | 42 / n/a | 0.0570 / n/a | 4.72 | 4.53 | 0.46 | pass |
| rand04_octo_x_1.85kg | 8 | 1.85 | 3.67 | livox_mid360 | +0.2% | 35 / n/a | 38 / n/a | 0.0398 / n/a | 10.51 | 6.72 | 0.32 | pass |
| rand05_octo_x_4.50kg | 8 | 4.50 | 1.78 | livox_mid360 | -0.0% | 34 / n/a | 41 / n/a | 0.0548 / n/a | 5.00 | 4.84 | 0.27 | pass |
| rand06_hex_x_1.12kg | 6 | 1.12 | 4.96 | zed | +0.1% | 35 / n/a | 46 / n/a | 0.0614 / n/a | 6.36 | 5.99 | 0.23 | pass |
| rand07_octo_x_5.88kg | 8 | 5.88 | 2.62 | zed | +0.0% | 31 / n/a | 37 / n/a | 0.0352 / n/a | 2.11 | n/a | nan | envelope capped at 2.11 m/s |
