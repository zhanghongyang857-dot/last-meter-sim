# B1 results: odometry drift and LiDAR correction

Effective track width from the calibration spin (encoders vs scan-to-map ICP): **0.585 m** (geometric value 0.400 m). Encoders reported 18.84 rad for a spin that ICP measured as 12.88 rad.

End-of-route error against ground truth. raw = geometric track width; calibrated = effective track width; ICP = calibrated odometry + scan-to-map ICP.

| Route | Speed | Raw pos (cm) | Raw yaw (°) | Calibrated pos (cm) | Calibrated yaw (°) | ICP pos (cm) | ICP yaw (°) | ICP max pos (cm) | ICP max yaw (°) |
|---|---|---|---|---|---|---|---|---|---|
| straight | 0.2 m/s | 0.3 | 0.0 | 0.3 | 0.0 | 0.0 | 0.11 | 0.1 | 0.13 |
| straight | 0.35 m/s | 0.7 | 0.0 | 0.7 | 0.0 | 0.1 | 0.11 | 0.1 | 0.13 |
| straight | 0.5 m/s | 1.9 | 0.0 | 1.9 | 0.0 | 0.0 | 0.13 | 0.4 | 0.13 |
| straight | 0.6 m/s | 2.8 | 0.0 | 2.8 | 0.0 | 0.0 | 0.11 | 0.6 | 0.14 |
| straight | 0.7 m/s | 3.9 | 0.0 | 3.9 | 0.0 | 0.1 | 0.11 | 0.7 | 0.13 |
| spin | 0.5 rad/s | 9.1 | 228.5 | 9.1 | 0.8 | 0.1 | 0.19 | 0.2 | 0.23 |
| spin | 0.8 rad/s | 5.0 | 228.5 | 5.0 | 1.1 | 0.1 | 0.23 | 0.2 | 0.28 |
| spin | 1.2 rad/s | 2.6 | 227.7 | 2.6 | 1.5 | 0.0 | 0.31 | 0.2 | 0.43 |
| spin | 1.6 rad/s | 1.6 | 229.9 | 1.6 | 2.5 | 0.1 | 0.36 | 0.2 | 0.72 |
| spin | 2.0 rad/s | 1.0 | 229.4 | 1.0 | 3.2 | 0.0 | 0.36 | 0.2 | 1.14 |
| square | 0.2 m/s | 163.5 | 116.4 | 5.7 | 2.3 | 0.0 | 0.11 | 0.2 | 0.33 |
| square | 0.3 m/s | 163.7 | 116.4 | 5.7 | 2.3 | 0.0 | 0.10 | 0.2 | 0.34 |
| square | 0.4 m/s | 164.1 | 116.4 | 5.8 | 2.3 | 0.1 | 0.09 | 0.3 | 0.35 |
| square | 0.5 m/s | 163.1 | 116.3 | 5.5 | 2.2 | 0.1 | 0.12 | 0.4 | 0.30 |
| square | 0.6 m/s | 164.6 | 116.4 | 5.6 | 2.2 | 0.0 | 0.12 | 0.6 | 0.33 |

## Method

- Routes (open-loop velocity commands from the start zone): straight 3 m; spin in place 2 turns; square with 1 m sides and 90° turn commands at 0.8 rad/s. One run per speed, 5 speeds per route (15 runs); the simulation is deterministic, so repeating a run with the same speed gives the same result.
- Heading error is cumulative (both headings unwrapped), so errors above 180° are not folded back.
- Ground truth: the Webots supervisor (referee), used only for evaluation. All three estimators start from the true start pose because this experiment measures drift, not initial localisation.
- ICP: scan-to-map point-to-point ICP on every LiDAR scan (12.5 Hz, every 2nd of 1636 points), map = walls, task-card stand, item boxes and drop-off signs; the 4 random obstacles are not in the map.
- Raw = geometric track width 0.40 m; calibrated = effective track width from the calibration spin, computed from encoders vs ICP only (the truth-based value is the same, 0.585 m).

## Reading the results

- **Straight lines are fine, turns are not.** Driving straight, heading error stays at 0° and position error is 0.3–3.9 cm over 3 m (growing with speed). Turning on the spot, the encoders report about 1.46× the real rotation: two commanded turns end about 230° off.
- **One calibration helps but is not enough.** With the effective track width the square closes to about 6 cm / 2°, but the residual spin error grows with turn rate (0.8° at 0.5 rad/s, 3.2° at 2.0 rad/s): slip depends on speed, so a single constant cannot remove it.
- **Scan-to-map ICP bounds the error.** With the known walls and fixtures as the map, the error stays below 1 cm and about 1° on every route.

## Limits

The simulated floor friction, a perfectly known map, a small wall-rich arena and Gaussian 3 cm LiDAR noise make this a best case. On the real robot we expect larger slip variation (floor, load, battery), map differences and occlusions by people and obstacles, so the plan is to repeat the calibration spin on the real floor and keep the speed-dependent turn limit.
