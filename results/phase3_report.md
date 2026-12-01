# Phase-3 report: perception, mapping and planning (MuJoCo, Drone A)

Wall time 2.0 min. Drone A uses its identified Vehicle Model; depth camera only, no prior map.

## Gate

| Criterion | Result |
| --- | --- |
| 3.6 Obstacle courses at governor speed, zero collisions over 20 runs | PASS (20/20 reached the goal cleanly, 0 collisions) |
| 3.5 v_max drops in fog | PASS |
| 3.7 Explores the test building | PASS (mapped 99%, 99%, 99% of the floor) |
| 3.3 Doorway handover without a jump | PASS (largest extra step 6.0 cm) |

## 1. Obstacle courses

| Seed | Result | Collisions | RA trips | Flight time (s) | Replans | Peak speed (m/s) | Median live v_max (m/s) | Min true clearance (m) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 0 | arrived | 0 | 0 | 31.2 | 3 | 5.62 | 5.81 | 0.42 |
| 1 | arrived | 0 | 0 | 21.9 | 2 | 5.62 | 5.81 | 0.48 |
| 2 | arrived | 0 | 0 | 29.7 | 3 | 5.61 | 5.81 | 0.46 |
| 3 | arrived | 0 | 0 | 29.9 | 4 | 5.31 | 5.81 | 0.33 |
| 4 | arrived | 0 | 0 | 22.4 | 2 | 5.64 | 5.81 | 0.53 |
| 5 | arrived | 0 | 0 | 33.6 | 6 | 5.35 | 5.81 | 0.56 |
| 6 | arrived | 0 | 0 | 27.6 | 2 | 5.63 | 5.81 | 0.57 |
| 7 | arrived | 0 | 0 | 22.5 | 2 | 5.63 | 5.81 | 0.21 |
| 8 | arrived | 0 | 0 | 23.2 | 2 | 5.63 | 5.81 | 0.22 |
| 9 | arrived | 0 | 0 | 19.3 | 1 | 5.63 | 5.81 | 0.48 |
| 10 | arrived | 0 | 0 | 17.0 | 1 | 5.64 | 5.81 | 0.21 |
| 11 | arrived | 0 | 0 | 35.1 | 6 | 5.45 | 5.81 | 0.41 |
| 12 | arrived | 0 | 0 | 25.4 | 3 | 5.56 | 5.81 | 0.36 |
| 13 | arrived | 0 | 0 | 24.7 | 2 | 5.51 | 5.81 | 0.41 |
| 14 | arrived | 0 | 0 | 25.7 | 3 | 5.61 | 5.81 | 0.29 |
| 15 | arrived | 0 | 0 | 18.9 | 1 | 5.63 | 5.81 | 0.36 |
| 16 | arrived | 0 | 0 | 22.2 | 3 | 5.63 | 5.81 | 0.42 |
| 17 | arrived | 0 | 0 | 27.0 | 3 | 5.34 | 5.81 | 0.43 |
| 18 | arrived | 0 | 0 | 19.4 | 1 | 5.61 | 5.81 | 0.34 |
| 19 | arrived | 0 | 0 | 22.5 | 2 | 5.63 | 5.81 | 0.53 |

Clearance is measured from the drone's centre to the nearest obstacle surface; the drone's own radius is 0.19 m.

## 2. Fog (course 0)

| Visibility | Median live d_sense (m) | Median live v_max (m/s) | Peak speed (m/s) | Flight time (s) | Collisions |
| --- | --- | --- | --- | --- | --- |
| clear | 5.00 | 5.81 | 5.62 | 31.2 | 0 |
| 8.0 m | 2.29 | 2.77 | 3.10 | 37.1 | 0 |
| 5.0 m | 1.55 | 1.47 | 1.70 | 49.6 | 0 |

## 3. Frontier exploration of the building (400 s budget)

| Building seed | Floor mapped | Ended because | Collisions | RA trips | Replans | Min true clearance (m) |
| --- | --- | --- | --- | --- | --- | --- |
| 0 | 99.4% | time | 0 | 0 | 86 | 0.33 |
| 1 | 99.5% | time | 0 | 0 | 159 | 0.37 |
| 2 | 99.5% | time | 0 | 0 | 50 | 0.29 |

## 4. Indoor/outdoor handover (odometry with 1 % drift + GNSS, lost indoors)

| Metric | Value |
| --- | --- |
| Largest estimate step beyond the true motion | 6.0 cm |
| Median error outdoors | 0.19 m |
| Largest error indoors (odometry only) | 0.22 m |
| GNSS used while indoors | 2% |
