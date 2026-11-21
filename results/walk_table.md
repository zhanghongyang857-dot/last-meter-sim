# Moving obstacle at walking speed (simulation, B2)

4 scenes, the box pushed across the card-view → pickup leg at 0.8–1.2 m/s (walking speed, as in B2) when the robot comes within 2 m of the crossing point; default stop-and-wait policy.

| Measure | Value |
|---|---|
| Box actually pushed | 4/4 |
| Robot stopped for the moving box | 4/4 |
| Contacts with the moving box / with any box | 0 / 0 |
| Minimum clearance to any box (cm), min / mean | 18.8 / 40.5 |
| Missions completed | 4/4 |
| Leg time card view → pickup (s), mean | 21.5 |


This is a short check: 10 scenes were planned and the runs were stopped after 4 because Webots repeatedly hung at start-up on this machine. Scene 3's box path was redrawn because the first draw pushed it through a static box.
