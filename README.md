# Last Meter Sim

A Webots digital twin of the NTU EEE Robotics Hackathon 2026 Track B (AGV) delivery task,
built on the same Pioneer 3-AT used in the competition.

Status: work in progress (November 2026). Code is written with AI assistance; the design,
experiments and analysis are directed by the author.

## What is modelled

| Competition (rules v1.4) | In this simulation |
|---|---|
| Pioneer 3-AT, skid steering, top speed ~0.7 m/s | Webots Pioneer 3-AT model, velocity clipped to 0.7 m/s |
| LSLIDAR M10P: 360°, 12 Hz, 0.22°, ±3 cm | 2D LiDAR: 360°, 1636 points (0.22°), 12.5 Hz (80 ms, nearest multiple of the 16 ms step), 3 cm noise |
| Orbbec Astra Pro: depth 0.6–8 m | Colour camera 640×480 and depth camera 0.6–8 m, 60° field of view |
| Velocity commands in, wheel odometry out | `lastmeter/robot_io.py` exposes only that, plus LiDAR and camera |
| Arena ~8 × 6 m, task card, 3 pickup stations (70×70 cm), 2 drop-off stations, obstacle zone, 60×80 cm bay | `lastmeter/arena.py`; positions are assumed until the official drawing is published |

Ground truth comes from a separate referee (Webots supervisor) and is used only for
evaluation (`lastmeter/truth.py`); control code never reads it.

## Run

```bash
tools/fetch_protos.sh                 # once: download the Pioneer 3-AT model (not redistributed)
uv venv --python 3.14 .venv && uv pip install --python .venv/bin/python numpy scipy opencv-python matplotlib
.venv/bin/python tools/make_tags.py   # AprilTag textures
.venv/bin/python tools/make_world.py  # world file from lastmeter/arena.py
LM_MODE=smoke LM_QUIT_AFTER=8 tools/run_batch.sh   # headless sensor check -> results/smoke.json
```

`controllers/*/runtime.ini` points Webots at `.venv/bin/python`; edit the path on another machine.

macOS 27 notes: Webots R2025a needs the nightly build (port-check fix), and `QT_PLUGIN_PATH`
must point at the bundled Qt plugins (set in `tools/run_batch.sh`). `tools/make_silent_webots.sh`
makes a windowless copy so batch runs do not pop up windows.

## Layout

```
lastmeter/     shared code: arena geometry, robot I/O, truth listener
controllers/   agv (the robot), referee (supervisor: ground truth, scenario control)
worlds/        generated world and AprilTag textures
tools/         world/tag generators, batch runner
experiments/   B1–B3 experiments
results/       figures, tables, logs
```

## Third-party resources

| Resource | Licence | Use |
|---|---|---|
| Webots R2025a (Cyberbotics) | Apache 2.0 | simulator |
| Pioneer 3-AT PROTO and textures | Webots assets licence (use with Webots only) | robot model, downloaded by `tools/fetch_protos.sh`, not committed |
| NumPy, SciPy, OpenCV, Matplotlib | BSD / Apache 2.0 | algorithms, AprilTag detection, plots |
| AI coding assistant (Claude) | — | code drafting under the author's direction |
