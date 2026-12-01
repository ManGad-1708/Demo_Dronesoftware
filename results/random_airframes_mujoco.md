# Random-airframe stress test (mujoco backend)

8 random airframes (seed 0); same code, no tuning. Wall time 0.6 min.

**Success rate: 8/8 = 100%** (target >= 90 %)

| Airframe | Motors | Mass (kg) | TW | Obstacle sensor | u_hover error | Latency id / true (ms) | tau id / true (ms) | drag id / true | v_max (m/s) | Course max err (m) | Result |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| rand00_octo_x_0.90kg | 8 | 0.90 | 4.37 | zed | +0.0% | 70 / 62 | 43 / 45 | 0.0172 / 0.0172 | 6.91 | 0.42 | pass |
| rand01_hex_x_6.90kg | 6 | 6.90 | 2.66 | zed | +0.0% | 46 / 42 | 90 / 90 | 0.0173 / 0.0173 | 5.89 | 0.43 | pass |
| rand02_octo_x_0.98kg | 8 | 0.98 | 3.64 | oak_d | +0.0% | 26 / 19 | 36 / 39 | 0.0125 / 0.0127 | 5.87 | 0.11 | pass |
| rand03_octo_x_0.81kg | 8 | 0.81 | 1.92 | realsense_d4xx | +0.0% | 31 / 25 | 41 / 42 | 0.0205 / 0.0205 | 4.69 | 0.13 | pass |
| rand04_octo_x_1.85kg | 8 | 1.85 | 3.67 | livox_mid360 | +0.1% | 32 / 26 | 59 / 60 | 0.0228 / 0.0228 | 11.89 | 0.29 | pass |
| rand05_octo_x_4.50kg | 8 | 4.50 | 1.78 | livox_mid360 | +0.0% | 21 / 18 | 68 / 67 | 0.0088 / 0.0088 | 5.00 | 0.25 | pass |
| rand06_hex_x_1.12kg | 6 | 1.12 | 4.96 | zed | +0.0% | 42 / 36 | 48 / 49 | 0.0200 / 0.0196 | 6.26 | 0.21 | pass |
| rand07_octo_x_5.88kg | 8 | 5.88 | 2.62 | zed | +0.0% | 74 / 68 | 60 / 61 | 0.0215 / 0.0216 | 6.25 | 0.50 | pass |
