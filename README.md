# Last Meter Sim

A small delivery robot in simulation. It reads a task card, picks the right station, drives around boxes, delivers, and parks itself.

We are team Last Meter, and we built this for Track B of the NTU EEE Robotics Innovation Hackathon 2026. The real robot is a Pioneer 3-AT that we can only use in booked lab slots, so we built a copy of it in [Webots](https://cyberbotics.com) to try our ideas first.

<p align="center"><img src="docs/demo_preview.gif" width="720" alt="One full delivery in simulation, 6 times faster than real time"></p>

<p align="center"><i>One full run, sped up 6×.</i> <a href="https://github.com/zhanghongyang857-dot/last-meter-sim/releases/download/v1.0/demo.mp4">Watch the full video (85 s)</a></p>

## What happens in a run

1. The robot leaves the start zone and reads the AprilTag on the task card. The tag says where to pick up and where to deliver.
2. It drives to the pickup station and checks the item's tag and colour on the way in.
3. It crosses a zone with two or three boxes in random places. Another box gets pushed across its path.
4. It stops at the drop-off station and logs the delivery.
5. It parks in a 60 × 80 cm bay, with only 5.5 cm to spare on each side.

The arena is known in advance, but the boxes are not. The robot finds those with its LiDAR.

## How well does it work?

Everything here is from simulation. We have not run it on the real robot yet.

| Test | Result |
|---|---|
| Full delivery, 30 random scenes | 100/100 points in all 30 |
| Box pushed at walking speed, 30 scenes | No contact, closest 14 cm |
| Parking, exact map | 20/20 full marks, at most 0.93 cm off to the side |
| Parking, map wrong by up to ±4 cm | 20/20 full marks |
| Parking, map wrong by up to ±6 cm | 18/20 full marks |

The points follow the competition rules, and the scenes in the full-delivery tests were not used for tuning. All tables are in [results/](results/README.md).

**When does it break?** We made the map wrong, delayed the commands, added wheel slip, dropped LiDAR points and dimmed the light, all at once, then turned everything up step by step. It kept full marks up to level 4 (map wrong by ±6 cm, 350 ms delay, 40% of LiDAR points lost). At level 5 it got full marks in 15 of 20 runs, and at level 6 in only 4 of 20. Parking is the first thing to go. [Details](results/stress_table.md)

## Three things we measured

**The wheels lie when the robot turns.** A skid-steer robot has to drag its wheels sideways to turn, so the encoders report about 1.46 times the real rotation. Below, the robot was told to drive a 1 m square. The wheels think it did. It didn't. Matching each LiDAR scan to the map keeps the error below 1 cm. [Details](results/b1_table.md)

<p align="center"><img src="results/b1_square_paths.png" width="420" alt="Path the wheels report, compared with the real path"></p>

**It needs about 0.56 m to stop from full speed.** That covers the wait for the next LiDAR scan, the delay, the braking and a safety margin. The delay and braking values are assumptions until we can measure them on the robot. Near the boxes we drive at half speed. [Details](results/b2_table.md)

**Parking is only as good as the map.** With an exact map the error stays below 1 cm. If the map is wrong, the robot parks in the wrong place and its own check says everything is fine. So the arena has to be measured carefully. [Details](results/park_robust_table.md)

## An extra: noticing when a delivery goes wrong

The competition assumes that the right item is waiting and the drop-off is free. We added checks for the wrong item, an empty pickup station and a blocked drop-off. The robot logs the problem, takes a photo and finishes the run. It caught all 30 problems we staged and raised no false alarms in 30 normal runs. [Details](results/anomaly_table.md)

## How it works

```mermaid
flowchart LR
  ENC[Wheel encoders] --> POSE[Where am I?]
  LID[LiDAR] --> POSE
  LID --> BOX[Where are the boxes?]
  CAM[Camera] --> TAG[Read tag and colour]
  TAG --> MIS[Mission steps]
  MIS --> PLAN[Plan a path, A*]
  POSE --> PLAN
  BOX --> PLAN
  PLAN --> DRIVE[Follow the path or park]
  POSE --> DRIVE
  DRIVE --> SAFE[Safety stop]
  BOX --> SAFE
  SAFE --> CMD[Wheel speeds]
```

There is no machine learning in it. It uses classic methods: ICP scan matching to find its position, A\* to plan, pure pursuit to follow the path, and OpenCV to read tags and colours.

The robot code only sees what the real robot would see: wheel readings, LiDAR and camera. A separate referee program knows the true positions and keeps the score. All robot access goes through `lastmeter/robot_io.py`, so that is the main file to replace for the real robot.

## Try it

You need macOS, [Webots R2025a](https://cyberbotics.com) in `/Applications`, and [uv](https://docs.astral.sh/uv/). We have only tested it on a Mac.

```bash
git clone https://github.com/zhanghongyang857-dot/last-meter-sim.git
cd last-meter-sim
tools/setup.sh                                   # Python packages, robot model, world
LM_MODE=smoke LM_QUIT_AFTER=8 tools/run_batch.sh  # quick check that the sensors work
.venv/bin/python experiments/mission_test.py 1   # one full delivery
```

Webots runs in the background, so no window opens. Each script in `experiments/` makes one or two of the tables in `results/` and overwrites the old ones.

| Folder | What is in it |
|---|---|
| `lastmeter/` | The robot's code. Start with `mission.py`. The `exp_*.py` files are the robot's side of the experiments |
| `controllers/` | The Webots programs for the robot and the referee |
| `experiments/` | Test scripts |
| `results/` | Tables, plots and data |
| `apriltag_test/` | Test for reading tags with a real camera (not done yet) |
| `worlds/`, `tools/` | The arena, setup and helper scripts |

## What to keep in mind

- The arena layout is our guess. The official drawing is not out yet; when it is, `lastmeter/arena.py` is the file to change.
- Simulation is kinder than reality. Uneven floor, glare and motion blur are not modelled, so expect lower numbers on the real robot.
- The video shows the version from November 2026. The robot has since learned to back away from boxes that come too close.

## Credits

Built by ZHANG Hongyang for team Last Meter.

It uses [Webots](https://cyberbotics.com) (Apache 2.0), NumPy, SciPy, OpenCV and Matplotlib. The Pioneer 3-AT model comes from Webots under its [assets licence](https://cyberbotics.com/webots_assets_license); it is downloaded during setup and is not included here. We used Claude as a coding assistant.
