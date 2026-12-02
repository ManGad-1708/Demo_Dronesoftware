# Phase-4 report: search-and-rescue mission layer (MuJoCo)

Wall time 4.4 min. Same mission code for both drones; the mission type and sensors come from the Capability Manifest.

## Gate

| Criterion | Result |
| --- | --- |
| 4.6 Finds >= 90 % of targets, zero collisions | PASS (39/40 = 98% found, 0 collisions in all 13 missions) |
| 4.2 Position error < 2 m | PASS (mean 0.17 m) |
| 4.4 Battery return-to-home | PASS |
| 4.4 Datalink loss: continue, then return to regain | PASS |
| 4.4 Estimator fault: hold, land, report | PASS |
| 4.4 Operator pause / resume / go-to / RTL | PASS |
| 4.1 Thermal detector on simulated frames | precision 0.91, recall 0.99, AP 0.91 |

## Mock SAR scenarios

| Scenario | Drone | Found | False positives | Mean position error (m) | Collisions | RA trips | Search coverage | Mission time (s) | Battery left | Landed at home |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| building 0 | A | 4/4 | 0 | 0.17 | 0 | 0 | 100% | 567 | 51% | yes |
| building 1 | A | 4/4 | 0 | 0.22 | 0 | 0 | 100% | 478 | 59% | yes |
| building 2 | A | 4/4 | 0 | 0.17 | 0 | 0 | 100% | 514 | 56% | yes |
| building 3 | A | 4/4 | 0 | 0.11 | 0 | 0 | 100% | 624 | 46% | yes |
| building 4 | A | 3/4 | 0 | 0.34 | 0 | 0 | 99% | 500 | 57% | yes |
| open field 0 (3 m/s wind) | B | 5/5 | 0 | 0.06 | 0 | 0 | 100% | 253 | 78% | yes |
| open field 1 (3 m/s wind) | B | 5/5 | 0 | 0.41 | 0 | 0 | 100% | 253 | 78% | yes |
| open field 2 (3 m/s wind) | B | 5/5 | 1 | 0.03 | 0 | 0 | 100% | 267 | 77% | yes |
| open field 3 (3 m/s wind) | B | 5/5 | 0 | 0.05 | 0 | 0 | 100% | 253 | 78% | yes |

The open fields each contain 3 hot non-human objects (38-50 deg C, car-sized); none was reported as a victim unless listed under false positives.

## Injected faults and operator commands (Drone B, open field)

### battery: PASS

Outcome: battery return-to-home; found 4/5; collisions 0; landed 0.1 m from home; battery left 27%.

| t (s) | Event |
| --- | --- |
| 0.0 | fingerprint u_hover 0.530 vs stored 0.528 (0.3%) ok |
| 12.24 | takeoff (outdoor search) |
| 60.07 | victim 0 at (51.2, 10.2) conf 0.84 |
| 106.27 | victim 1 at (24.4, 24.5) conf 0.85 |
| 134.46 | battery 34%: returning home (needs 19.0 Wh + reserve) |
| 136.03 | victim 2 at (74.4, 45.5) conf 0.81 |
| 137.36 | returning home: battery return-to-home |
| 217.42 | landed at (-5.1, -5.0) |

### link: PASS

Outcome: search finished; found 5/5; collisions 0; landed 0.3 m from home; battery left 66%.

| t (s) | Event |
| --- | --- |
| 0.0 | fingerprint u_hover 0.527 vs stored 0.528 (0.2%) ok |
| 12.22 | takeoff (outdoor search) |
| 50.0 | datalink lost: continuing autonomously, storing detections |
| 69.41 | victim 1 at (95.9, 10.4) conf 0.88 |
| 77.89 | candidate 2 at (93.0, 5.0): re-observing |
| 89.7 | candidate 2 not seen again: rejected |
| 108.05 | victim 0 at (90.2, 7.1) conf 0.74 |
| 110.01 | no datalink for 60 s: returning to regain it |
| 122.09 | victim 4 at (54.1, 20.9) conf 0.81 |
| 138.0 | home reached without datalink: loitering |
| 150.01 | datalink restored |
| 150.5 | datalink back: resuming search |
| 197.09 | victim 5 at (45.3, 31.1) conf 0.84 |
| 200.33 | victim 6 at (28.2, 27.1) conf 0.93 |
| 209.54 | candidate 3 at (93.1, 5.3): re-observing |
| 268.25 | victim 7 at (36.4, 50.5) conf 0.82 |
| 324.88 | coverage pattern complete |
| 324.88 | returning home: search finished |
| 402.52 | landed at (-5.1, -5.2) |

### fault: PASS

Outcome: landed after fault; found 1/5; collisions 0; landed 102.8 m from home; battery left 89%.

| t (s) | Event |
| --- | --- |
| 0.0 | fingerprint u_hover 0.526 vs stored 0.528 (0.6%) ok |
| 12.21 | takeoff (outdoor search) |
| 59.44 | victim 0 at (48.1, 5.9) conf 0.84 |
| 70.01 | runtime assurance: estimator unhealthy |
| 70.01 | holding, then landing; last state (90.7, -0.0, 30.0) |

### operator: PASS

Outcome: operator return-to-launch; found 1/5; collisions 0; landed 0.5 m from home; battery left 83%.

| t (s) | Event |
| --- | --- |
| 0.0 | fingerprint u_hover 0.526 vs stored 0.528 (0.5%) ok |
| 12.3 | takeoff (outdoor search) |
| 45.0 | operator: pause |
| 45.71 | paused: holding position |
| 55.0 | operator: resume |
| 55.21 | resume received |
| 70.0 | operator: goto (60.0, 30.0) |
| 81.97 | victim 0 at (64.2, 27.1) conf 0.80 |
| 85.64 | go-to (60.0, 30.0): arrived |
| 120.01 | operator: rtl |
| 122.92 | returning home: operator return-to-launch |
| 201.98 | landed at (-5.5, -5.1) |

## Thermal detector (classical, on simulated LWIR frames)

300 frames from random poses at 20-40 m over random fields; 117 unoccluded people in view; 127 detections. Precision 0.91, recall 0.99, 11-point AP 0.91. A detection counts when it covers a true person's projected position (+/- 2 px).

Replays: [indoor](gcs_indoor.html), [outdoor](gcs_outdoor.html).
