# Precise parking (simulation, B3)

20 trials. The robot is dropped within ±15 cm and ±10° of the pre-park point (1 m before the bay) and only assumes it is exactly there; it relocalises with ICP, aligns, enters at 0.1 m/s with lateral/heading feedback, re-checks heading, and backs out to retry if the lateral error exceeds 3 cm (max 2 attempts). Scored with the rules: all four wheels inside the 60 × 80 cm bay = 20, minus 5 per wheel on/over the line, minus 5 if heading error > 15°.

| Measure | Mean | Std | Max abs |
|---|---|---|---|
| Lateral error (cm) | -0.14 | 0.45 | 0.93 |
| Along-bay error (cm) | -0.40 | 0.03 | 0.46 |
| Heading error (°) | +0.01 | 0.38 | 0.71 |

Full score (20/20): **20/20** trials; mean score 20.0. Retries used: 0/20. Mean time from pre-park to parked: 22 s.

Lateral margin per side is 5.5 cm (bay 60 cm, wheel track outer width 49 cm).

## Limits

This is a best case: localisation in simulation is accurate to about 1 mm, so the result shows that the staged controller itself converges well inside the margin, not what the real robot will achieve. On the real robot the error budget is dominated by localisation (expected a few cm from LiDAR on the real floor), which is why the controller re-checks and backs out to retry above 3 cm, and why we plan to add the bay's own markings (camera) for the final centimetres if the official bay has them.
