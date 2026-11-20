# Obstacle avoidance (simulation)

Static boxes are detected as LiDAR points that do not belong to the known map, clustered, tracked, and added to the planner's map (A* replans); a box whose cluster moves faster than 0.08 m/s is treated as moving and the robot stops until its predicted path is clear. Independently, anything in the driving corridor closer than the B2 stopping distance stops the robot. Speed is limited to 0.35 m/s in and near the obstacle zone.

## Static obstacles

10 missions (start -> card view -> pickup -> drop-off). Scoring: item 5: 10 with no contact, minus 5 per contact.

| Measure | Value |
|---|---|
| Missions completed (all 3 stops reached) | 10/10 |
| All stops inside the 70 × 70 cm boxes | 10/10 |
| Contacts (total) | 0 |
| Minimum clearance to any box (cm), min / mean | 17.1 / 36.7 |
| Mission time (s), mean / max | 57 / 74 |
| Stops (waits), mean per mission | 7.8 |
| Score | 10.0 / 10 mean, full marks in 10/10 |

## Moving obstacle

10 missions (start -> card view -> pickup -> drop-off). Scoring: item 6: 10 if the robot stops or detours without contact (box pushed in 10/10 runs; robot stopped for the moving box in 10/10).

| Measure | Value |
|---|---|
| Missions completed (all 3 stops reached) | 10/10 |
| All stops inside the 70 × 70 cm boxes | 10/10 |
| Contacts (total) | 0 |
| Minimum clearance to any box (cm), min / mean | 18.7 / 34.2 |
| Mission time (s), mean / max | 54 / 64 |
| Stops (waits), mean per mission | 12.4 |
| Score | 10.0 / 10 mean, full marks in 10/10 |

## Limits

Boxes in simulation are perfect rectangles with no people, legs or reflective surfaces around them, and the moving box follows a straight scripted path at constant speed. The referee's pushed box in the final may start, stop or change speed; the stop-and-wait rule does not rely on constant speed, but the detection threshold (0.08 m/s) and the 1.5 s prediction horizon are tuned on this simulation only.
