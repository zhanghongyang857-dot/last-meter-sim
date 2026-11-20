# B2 results: stopping distance with a 12 Hz LiDAR

Trigger: stop as soon as a scan shows an object in the driving corridor (±0.35 m) within 1.0 m of the front bumper. 5 runs per row, box shifted so the crossing falls at different points of the 80 ms scan cycle. Distances are from the moment the true gap crossed the trigger to standstill.

| Decel limit | Speed (m/s) | Detection delay (ms), mean / max | Travel after crossing (cm), mean / max | Estimate (cm) |
|---|---|---|---|---|
| none (physics) | 0.2 | 0 / 32 | 0.6 / 1.3 | — (physics only) |
| none (physics) | 0.35 | 16 / 48 | 1.9 / 3.0 | — (physics only) |
| none (physics) | 0.5 | 16 / 48 | 3.6 / 5.2 | — (physics only) |
| none (physics) | 0.7 | 16 / 48 | 6.3 / 8.6 | — (physics only) |
| 1.0 m/s² | 0.2 | 0 / 32 | 2.5 / 3.1 | 3.6 (worst-case scan wait + v²/2a) |
| 1.0 m/s² | 0.35 | 16 / 48 | 7.5 / 8.6 | 8.9 (worst-case scan wait + v²/2a) |
| 1.0 m/s² | 0.5 | 16 / 48 | 14.5 / 16.1 | 16.5 (worst-case scan wait + v²/2a) |
| 1.0 m/s² | 0.7 | 16 / 48 | 27.3 / 29.5 | 30.1 (worst-case scan wait + v²/2a) |
| 0.5 m/s² | 0.2 | 0 / 32 | 4.5 / 5.1 | 5.6 (worst-case scan wait + v²/2a) |
| 0.5 m/s² | 0.35 | 16 / 48 | 13.7 / 14.8 | 15.0 (worst-case scan wait + v²/2a) |
| 0.5 m/s² | 0.5 | 16 / 48 | 27.0 / 28.6 | 29.0 (worst-case scan wait + v²/2a) |
| 0.5 m/s² | 0.7 | 32 / 64 | 52.9 / 55.2 | 54.6 (worst-case scan wait + v²/2a) |

## Reading the results

- The detection delay is bounded by the scan period: the box is seen at the first scan after it crosses the trigger, 0–80 ms later.
- With a 1 m/s² ramp the robot needs about 0.3 m from 0.7 m/s; the simulation adds no processing or motor latency, so on the real robot we add the measured latency budget (about 0.15 s, 0.1 m at 0.7 m/s) and a 0.15 m margin, giving the ~0.6 m trigger distance used in the proposal.
- Halving the speed to 0.35 m/s cuts the distance by more than a factor of three (27 cm to 7.5 cm at 1 m/s²), which is why the obstacle zone is driven at 0.35 m/s.

## Limits

The simulated motors stop almost instantly when no ramp is applied; the real base controller's deceleration is unknown until training, so the 1.0 and 0.5 m/s² rows bracket it. Processing and command latency are zero in simulation.
