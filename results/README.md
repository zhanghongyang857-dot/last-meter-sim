# Results

Each table is written by one script in `experiments/`. The numbers behind it are in `data/`. Raw logs are not in the repository; run the script to make them again.

| Table | What was tested | Script |
|---|---|---|
| [anomaly](anomaly_table.md) | 30 normal deliveries and 30 with something wrong | `anomaly_test.py` |
| [stress](stress_table.md) | Full delivery with map error, delay, slip, lost LiDAR points and poor light together | `stress_test.py` |
| [mission](mission_table.md) | Full delivery on 10 random scenes, scored item by item | `mission_test.py` |
| [walk](walk_table.md) | Full delivery with a box pushed at walking speed | `walk_test.py` |
| [b1](b1_table.md) | Odometry drift and LiDAR correction | `b1_drift.py` |
| [b2](b2_table.md) | Stopping distance | `b2_braking.py` |
| [park](park_table.md) | Parking with an exact map | `nav_park.py` |
| [park_robust](park_robust_table.md) | Parking with a wrong map | `park_robust.py` |
| [nav](nav_table.md) | Stopping inside the station boxes | `nav_park.py` |
| [b5](b5_table.md) | Reading tags and colours at different distances and angles | `b5_vision.py` |
| [avoid](avoid_table.md) | Static and moving boxes (earlier version of the avoidance code) | `avoid_test.py` |
| [yield](yield_table.md) | Waiting for a moving box, or slowing down and passing behind it (earlier version) | `yield_test.py` |
