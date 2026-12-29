# Full mission with combined disturbances (simulation)

20 random scenes per level (seed 3005, not used for tuning), same scenes at every level. In all levels the pushed box stops part-way and then goes on, half of the time in another direction.

| Level | Map error | Latency | Track width error + drifting slip | LiDAR points lost | Light: brightness, colour cast | Mean score | Lowest | Full score | Contacts | Points lost in (runs) |
|---|---|---|---|---|---|---|---|---|---|---|
| 0 | ±0 cm | 0 ms | 0 % + ±0 % | 0 % | even | 100.0 | 100 | 20/20 | 0 | – |
| 1 | ±1 cm | 80 ms | 5 % + ±5 % | 5 % | 70 %, ±10 % | 100.0 | 100 | 20/20 | 0 | – |
| 2 | ±2 cm | 150 ms | 10 % + ±10 % | 10 % | 45 %, ±20 % | 100.0 | 100 | 20/20 | 0 | – |
| 3 | ±4 cm | 250 ms | 15 % + ±15 % | 25 % | 30 %, ±30 % | 100.0 | 100 | 20/20 | 0 | – |
| 4 | ±6 cm | 350 ms | 20 % + ±20 % | 40 % | 20 %, ±40 % | 100.0 | 100 | 20/20 | 0 | – |
| 5 | ±8 cm | 500 ms | 25 % + ±25 % | 50 % | 12 %, ±50 % | 97.2 | 87 | 15/20 | 2 | 9 park precisely (3), 6 moving obstacle (2) |
| 6 | ±12 cm | 700 ms | 35 % + ±35 % | 65 % | 6 %, ±60 % | 66.9 | 25 | 4/20 | 4 | 9 park precisely (13), 3 reach pickup (11), 4 identify item (10), 7 deliver and report (8) |

## Limits

The disturbances are models: slip is applied to the encoder readings, light to the camera image. Uneven floor, glare and motion blur are not modelled.
