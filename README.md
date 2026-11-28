# Last Meter Sim

**A Webots digital twin of the NTU EEE Robotics Hackathon 2026 Track B delivery task.** A Pioneer 3-AT with a simulated M10P LiDAR and an RGB-D camera completes the whole mission autonomously: read the task card, identify the item, avoid static and moving boxes, deliver and report, and park in a 60 × 80 cm bay. We also used the simulation to measure odometry drift, stopping distance and parking accuracy before getting the real robot.

<p align="center"><img src="docs/demo_preview.gif" width="720" alt="Demo: one continuous run, played at 6× speed"></p>

*One continuous run at 6× speed, with the status log overlaid.* ▶ [Full video (85 s, MP4)](https://github.com/zhanghongyang857-dot/last-meter-sim/releases/download/v1.0/demo.mp4)

Built in November 2026 by ZHANG Hongyang (team Last Meter). Every result below comes from simulation, and the arena layout is our own assumption until the official drawing is published.

## Results at a glance

| Competition item (rules 6.3) | Max | How | Simulation result |
|---|---|---|---|
| 1 Autonomous start | 5 | One launch, state machine | 10/10 scenes |
| 2 Read task card | 10 | AprilTag 36h11, 7-frame vote | 10/10 scenes; 100% when the whole tag is in view |
| 3 Reach pickup station | 10 | Wheel odometry + scan-to-map ICP, A\*, pure pursuit | 36/36 stops inside the 70 × 70 cm box (mean 3.8 cm from centre) |
| 4 Identify item | 15 | Tag code + HSV colour, read on the approach at ~0.9 m | 10/10 scenes |
| 5 Static obstacles | 10 | Unmapped LiDAR clusters → map → A\* replans | 10/10 runs, 0 contacts, ≥ 17 cm clearance |
| 6 Moving obstacle | 10 | Track clusters; stop and wait while a moving one is near the path | 10/10 runs, robot stopped for the box in 10/10, 0 contacts |
| 7 Deliver and report | 15 | Navigate to the drawn station, log the delivery | 10/10 scenes |
| 8 Status log | 5 | Time-stamped log (also overlaid on the video) | 10/10 scenes |
| 9 Park precisely | 20 | Pre-park pose → align → slow entry with lateral/heading feedback → check, retry | 20/20 full score; lateral ≤ 0.93 cm, heading ≤ 0.71° |
| **Full mission** | **100** | | **100/100 on 10 random scenes**, 85 s mean ([table](results/mission_table.md)) |

## The three technical questions, measured

**B1. Why skid-steer odometry drifts, and how much LiDAR fixes it.** Turning on the spot, the encoders report about 1.46× the real rotation, so two commanded turns end about 230° off; a commanded 1 m square turns only about 61° at each corner and never closes, while raw odometry "sees" a perfect square. One calibration spin (encoders vs scan matching) gives an effective track width of 0.585 m (geometric 0.40 m) and cuts the error to 1–3°, but the residual grows with turn rate. Scan-to-map ICP keeps the error under 1 cm and about 1° on all 15 runs. [Table](results/b1_table.md)

<p align="center"><img src="results/b1_square_paths.png" width="420" alt="B1: commanded 1 m square, odometry vs truth"></p>
<p align="center"><img src="results/b1_heading_error.png" width="720" alt="B1: heading error over time"></p>

**B2. Stopping distance with a 12 Hz LiDAR.** 60 runs over 4 speeds, 3 deceleration limits and 5 scan phases. With a 1 m/s² ramp the robot needs 27–30 cm from 0.7 m/s and 7.5 cm from 0.35 m/s, always inside the upper estimate v·(T_scan + T_step) + v²/2a. On the real robot the trigger distance is d = v·(T_scan + T_lat) + v²/2a + margin ≈ 0.56 m at 0.7 m/s (latency and deceleration still assumptions). [Table](results/b2_table.md)

<p align="center"><img src="results/b2_stopping_distance.png" width="420" alt="B2: stopping distance vs speed"></p>

**B3. Precise parking.** The lateral margin is only 5.5 cm per side. The robot is dropped within ±15 cm and ±10° of the pre-park point without knowing the offset, relocalises, aligns and enters at 0.1 m/s; 20/20 trials score full marks. [Table](results/park_table.md)

<p align="center"><img src="results/park_errors.png" width="420" alt="B3: parking errors over 20 trials"></p>

Other tables: [recognition envelope](results/b5_table.md) (a tag cut by the image border is never misread, only not decided — which is why the item is read from 0.9 m), [navigation](results/nav_table.md), [obstacles](results/avoid_table.md), [stop-and-wait vs predictive yielding](results/yield_table.md), [box pushed at walking speed](results/walk_table.md).

## How it works

```mermaid
flowchart LR
  subgraph Sensors
    ENC[Wheel encoders]
    LID[2D LiDAR 12 Hz]
    CAM[RGB camera]
  end
  ENC --> ODO[Odometry<br/>effective track 0.585 m]
  LID --> ICP[Scan-to-map ICP]
  ODO --> LOC[Pose estimate]
  ICP --> LOC
  LID --> OBS[Unmapped points →<br/>clusters → tracks]
  OBS -->|static| MAP[Grid map]
  MAP --> PLAN[A* planner]
  OBS -->|moving / too close| GATE[Stop and wait]
  LOC --> PP[Pure pursuit]
  PLAN --> PP
  CAM --> VIS[AprilTag + colour,<br/>multi-frame vote]
  VIS --> SM[Mission state machine<br/>+ status log]
  LOC --> PARK[Staged parking]
  SM --> PP
  SM --> PARK
  GATE --> CMD[Velocity command]
  PP --> CMD
  PARK --> CMD
```

The robot only uses what the real platform exposes (velocity in, wheel odometry out, LiDAR, camera) through `lastmeter/robot_io.py`. Ground truth comes from a separate referee (a Webots supervisor) and is used only for scoring.

| Competition (rules v1.4) | In this simulation |
|---|---|
| Pioneer 3-AT, skid steering, ~0.7 m/s | Webots Pioneer 3-AT, velocity clipped to 0.7 m/s |
| LSLIDAR M10P: 360°, 12 Hz, 0.22°, ±3 cm | 360°, 1636 points, 12.5 Hz (80 ms, nearest multiple of the 16 ms step), 3 cm noise |
| Orbbec Astra Pro, depth 0.6–8 m | Colour camera 640 × 480 and depth camera 0.6–8 m, 60° field of view |
| Arena ~8 × 6 m with stations, obstacle zone and bay | `lastmeter/arena.py` (assumed layout) |

## Limits

Simulation is a best case: the map is exact, the floor friction is uniform, lighting is even and the boxes are perfect rectangles, so localisation is accurate to about a millimetre and every number above is an upper bound for the real robot. What carries over is the method and the margins: the calibration spin, the speed-dependent stop distance, reading tags from a distance, and a parking controller that checks itself and retries. On the real robot we will repeat the calibration on the real floor, measure latency and deceleration, and re-tune thresholds. Scripts for a real-camera AprilTag accuracy test (calibration, distance and angle under different lighting) are in `apriltag_test/`.

## Reproduce

```bash
tools/setup.sh                                              # venv, robot model, runtime files, world
LM_MODE=smoke LM_QUIT_AFTER=8 tools/run_batch.sh            # sensor check
.venv/bin/python experiments/b1_drift.py                    # B1
.venv/bin/python experiments/b2_braking.py                  # B2
.venv/bin/python experiments/b5_vision.py                   # recognition
.venv/bin/python experiments/nav_park.py                    # navigation and parking (B3)
.venv/bin/python experiments/avoid_test.py                  # obstacles
.venv/bin/python experiments/mission_test.py 10             # full mission
```

Every experiment script also accepts `--skip-runs` to rebuild its table from the logged runs. Tested with Webots R2025a on macOS; batch runs use a windowless copy of Webots made by `tools/make_silent_webots.sh`.

```
lastmeter/     robot I/O, odometry, ICP, planning, avoidance, vision, behaviours, mission
controllers/   agv (the robot) and referee (ground truth, scene control, scoring data, video overlay)
experiments/   one script per result table
results/       tables and figures
apriltag_test/ real-camera calibration and accuracy test scripts
worlds/        generated world and AprilTag textures
tools/         setup, world and tag generators, batch runner
```

## Third-party resources and AI use

| Resource | Licence | Use |
|---|---|---|
| Webots R2025a (Cyberbotics) | Apache 2.0 | simulator |
| Pioneer 3-AT PROTO and textures | Webots assets licence (use with Webots only) | robot model, downloaded by `tools/fetch_protos.sh`, not committed |
| NumPy, SciPy, OpenCV, Matplotlib | BSD / Apache 2.0 | algorithms, AprilTag detection, plots |
| Claude (Anthropic), AI coding assistant | — | drafted the code under the author's direction; all results were produced by running it |
