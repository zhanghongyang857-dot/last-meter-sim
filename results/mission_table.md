# Full mission on random scenes (simulation)

10 scenes, each with a random task card, item arrangement, 2–3 static boxes, a box pushed across the path, and a random start placement. Scored with rules 6.3 (items) and 6.5 (collision penalty, −3 each). Ground truth is used only for scoring.

| Item | Max | Mean | Full marks |
|---|---|---|---|
| 1 autonomous start | 5 | 5.0 | 10/10 |
| 2 read task card | 10 | 10.0 | 10/10 |
| 3 reach pickup | 10 | 10.0 | 10/10 |
| 4 identify item | 15 | 15.0 | 10/10 |
| 5 static obstacles | 10 | 10.0 | 10/10 |
| 6 moving obstacle | 10 | 10.0 | 10/10 |
| 7 deliver and report | 15 | 15.0 | 10/10 |
| 8 status log | 5 | 5.0 | 10/10 |
| 9 park precisely | 20 | 20.0 | 10/10 |
| **Total (after penalties)** | 100 | **100.0** | 10/10 |

Mission time: mean 85 s, max 94 s (limit 480 s). Minimum clearance to any box: 16.7 cm.

The pushed box was triggered in 10/10 scenes and the robot stopped for it in 10/10. Scorer check: the same scorer gives 54/100 to scene 0 with a wrong card, wrong colour, a 6 cm parking offset and two contacts injected.

## Example status log (scene 0)

```
[   0.64 s] START        autonomous start
[   8.06 s] READ_CARD    card read: pickup station 1, drop-off station 1
[   8.10 s] GO_PICKUP    to pickup station 1
[  30.82 s] IDENTIFY     item identified: code 11, colour green
[  34.16 s] AT_PICKUP    stopped at pickup station 1
[  34.22 s] GO_DROPOFF   to drop-off station 1
[  53.86 s] DELIVERED    delivered item 11 (green) to drop-off station 1
[  53.89 s] PARK         parking
[  85.89 s] PARKED       parked
[  85.92 s] DONE         mission complete
```

## Limits

Everything here inherits the simulation's best-case sensing (see the B1, recognition, parking and obstacle tables). The arena layout is our assumption until the official drawing is published; only lastmeter/arena.py needs to change when it is.
