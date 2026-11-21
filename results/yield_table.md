# Moving obstacle: stop-and-wait vs predictive yielding (simulation)

9 scenes, each run once with each policy (same box path, speed and trigger). The box is pushed across the card-view → pickup leg at 0.25–0.4 m/s when the robot comes within 2 m of the crossing point. *Wait* stops while the box's predicted path is near ours; *predict* rolls the robot along its path and the box along its tracked velocity for 3 s and drives at the highest speed (100/75/50/30/15 % of the limit) that keeps 0.70 m between centres, so it slows down and passes behind the box.

| Measure | Stop and wait | Predictive yielding |
|---|---|---|
| Leg time card view → pickup (s), mean | 24.8 | 22.9 |
| Mission time (s), mean | 49.4 | 47.5 |
| Time standing still (s), mean | 4.2 | 0.1 |
| Full stops per run, mean | 4.2 | 2.4 |
| Slow-downs per run, mean | 0.0 | 8.9 |
| Contacts (total) | 0 | 0 |
| Minimum clearance to any box (cm), min / mean | 19.8 / 38.6 | 20.7 / 28.8 |
| Runs completed with every stop inside its box | 9/9 | 9/9 |
| Box actually pushed | 9/9 | 9/9 |

Paired by scene, predictive yielding saves 2.0 s on the crossed leg on average (median 2.2 s, range -1.8 to 3.8 s; faster in 8/9 scenes, within ±0.2 s in 0, slower in 1).

## Limits

The pushed box moves in a straight line at constant speed, so its tracked velocity is a good predictor. A box that a person stops or turns makes the 3 s roll-out wrong; the robot then still has the B2 front-gap stop as the last line of defence (unchanged in both policies). Item 6 is scored on avoiding contact, not on time, so on the real robot we keep stop-and-wait as the default and switch on predictive yielding only after it is tested with a hand-pushed box.

## Why 9 scenes

10 scenes were planned; the 10th was stopped because Webots repeatedly hung at start-up on this machine (a simulator issue, not the controller: the same scene ran normally when started alone). Only completed pairs are reported.
