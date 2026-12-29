# Parking with an imperfect map, latency and slip calibration (simulation, B3)

20 trials per level, same drop poses (±15 cm, ±10°). LiDAR noise is 3 cm in every level.

| Map error | Command latency | Track width error | Lateral RMS (cm) | Lateral max (cm) | Heading max (°) | Full score | Mean score | Retries |
|---|---|---|---|---|---|---|---|---|
| ±0 cm | 0 ms | +0 % | 0.47 | 0.93 | 0.71 | 20/20 | 20.0 | 0 |
| ±0 cm | 150 ms | +10 % | 0.54 | 1.00 | 0.73 | 20/20 | 20.0 | 0 |
| ±2 cm | 150 ms | +10 % | 1.16 | 2.68 | 0.68 | 20/20 | 20.0 | 0 |
| ±4 cm | 150 ms | +10 % | 1.97 | 4.37 | 0.90 | 20/20 | 20.0 | 0 |
| ±6 cm | 150 ms | +10 % | 3.28 | 5.90 | 0.87 | 18/20 | 19.0 | 0 |

The lateral margin is 5.5 cm per side. A wrong map shifts the robot's estimate and its self-check by the same amount, so the retry cannot catch it: the arena must be measured, or the bay itself must be seen.

## Limits

Map errors are drawn uniformly and independently for each wall and fixture; walls stay straight and parallel. Uneven floor, camera use and changing slip are not modelled.
