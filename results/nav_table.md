# Navigation stop accuracy (simulation)

12 missions (start -> card view -> pickup -> drop-off), 36 stops. A* on a 5 cm grid (robot inflated 0.33 m), pure pursuit at up to 0.5 m/s, turn on the spot to the stop heading. The robot is dropped anywhere within ±25 cm / ±15° of the start-zone centre and only assumes it is at the centre.

| Measure | Mean | Max |
|---|---|---|
| Distance from box centre (cm) | 3.8 | 6.1 |
| Heading error at stop (°) | 1.3 | 1.4 |
| Localisation error at stop (cm) | 0.06 | 0.12 |

Footprint fully inside the 70 × 70 cm box: **36/36** stops (arrived 36/36). Mission time: mean 39 s.

Obstacles are removed in this test; avoidance is tested separately (avoid_table.md).

## Limits

Localisation here is nearly perfect (about 1 mm) because the simulated map is exact and the arena is small and wall-rich; the stop error is therefore set by the controller tolerances (4 cm, 1.5°), not by sensing. On the real robot the localisation error will be larger (see B1 limits), so the 10 cm margin in the 70 × 70 cm box is what we rely on.
