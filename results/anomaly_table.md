# Delivery anomaly detection with photo proof (simulation)

30 staged anomalies (10 of each kind) and 30 normal deliveries, all in random scenes with 2–3 static boxes and the pushed box. Checks use only the tag code, the box colour and LiDAR occupancy (`lastmeter/anomaly.py`). The first 10 normal scenes were run again with the checks off. Seed 3001, not used while tuning.

| Staged anomaly | Detected as staged | Other alarms | Both photos stored | Mission finished and parked | Contacts |
|---|---|---|---|---|---|
| colour mismatch | 10/10 | 0 | 10/10 | 10/10 | 0 |
| pickup empty | 10/10 | 0 | 10/10 | 10/10 | 0 |
| dropoff occupied | 10/10 | 0 | 10/10 | 10/10 | 0 |

| Normal deliveries | Checks on | Checks off |
|---|---|---|
| False alarms | 0 in 30 runs | – |
| Full score (100) | 30/30 | 10/10 |
| Mission time (s), mean, same 10 scenes | 88.5 | 88.0 |
| Contacts (total) | 0 | 0 |
| Mean score | 100.0 | 100.0 |

Paired time difference (on − off): mean +0.50 s, range +0.05 to +0.72 s.

## Limits

Even lighting, exact box colours and an exact map make these checks easier than on the real robot. The colour check needs an order list that says which colour belongs to which code; if the organiser's codes and colours are drawn independently, only the other two checks apply. An object lower than the LiDAR plane is not seen.
