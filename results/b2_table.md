# B2 results: stopping distance with a 12 Hz LiDAR

Trigger: stop as soon as a scan shows an object in the driving corridor (±0.35 m) within 1.0 m of the front bumper. 5 runs per row, box shifted so the crossing falls at different points of the 80 ms scan cycle. Distances are from the moment the true gap crossed the trigger to standstill.

| Decel limit | Speed (m/s) | Detection delay (ms), min / mean / max | Travel after crossing (cm), mean / max | Upper estimate (cm) |
|---|---|---|---|---|
| none (physics) | 0.2 | -16 / 16 / 48 | 0.6 / 1.3 | — (physics only) |
| none (physics) | 0.35 | 0 / 32 / 64 | 1.9 / 3.0 | — (physics only) |
| none (physics) | 0.5 | 0 / 32 / 64 | 3.6 / 5.2 | — (physics only) |
| none (physics) | 0.7 | 0 / 32 / 64 | 6.3 / 8.6 | — (physics only) |
| 1.0 m/s² | 0.2 | -16 / 16 / 48 | 2.5 / 3.1 | 3.9 |
| 1.0 m/s² | 0.35 | 0 / 32 / 64 | 7.5 / 8.6 | 9.5 |
| 1.0 m/s² | 0.5 | 0 / 32 / 64 | 14.5 / 16.1 | 17.3 |
| 1.0 m/s² | 0.7 | 0 / 32 / 64 | 27.3 / 29.5 | 31.2 |
| 0.5 m/s² | 0.2 | -16 / 16 / 48 | 4.5 / 5.1 | 5.9 |
| 0.5 m/s² | 0.35 | 0 / 32 / 64 | 13.7 / 14.8 | 15.6 |
| 0.5 m/s² | 0.5 | 0 / 32 / 64 | 27.0 / 28.6 | 29.8 |
| 0.5 m/s² | 0.7 | 16 / 48 / 80 | 52.9 / 55.2 | 55.7 |

Upper estimate: d = v·(T_scan + T_step) + v²/(2a), with T_scan = 80 ms (worst-case wait for the next scan) and T_step = 16 ms (the stop command acts on the next control step).

## Reading the results

- The box is seen at the first scan after it crosses the trigger, so the delay is bounded by the 80 ms scan period. A small negative delay means the scan triggered slightly early: the 3 cm LiDAR noise can put a point inside the trigger before the true gap reaches it, which matters most at low speed.
- With a 1 m/s² ramp the robot needs about 0.3 m from 0.7 m/s, inside the upper estimate in every run.
- Halving the speed to 0.35 m/s cuts the distance by more than a factor of three (27 cm to 7.5 cm at 1 m/s²), which is why the obstacle zone is driven at 0.35 m/s.

## From the measurement to the trigger distance on the real robot

d_trigger = v·(T_scan + T_lat) + v²/(2a) + margin

T_scan = 0.083 s is the nominal M10P period (12 Hz; the simulation uses 80 ms); T_lat (perception, planning and command latency on the Raspberry Pi) and a (the base controller's deceleration) are **assumptions** until we can measure them on the real robot: with T_lat = 0.15 s, a = 1.0 m/s² and a 0.15 m margin, d_trigger ≈ 0.16 + 0.25 + 0.15 ≈ 0.56 m at 0.7 m/s and ≈ 0.08 + 0.06 + 0.15 ≈ 0.29 m at 0.35 m/s.

## Limits

The simulated motors stop almost instantly when no ramp is applied; the real base controller's deceleration is unknown until training, so the 1.0 and 0.5 m/s² rows bracket it. Processing latency is zero in simulation.
