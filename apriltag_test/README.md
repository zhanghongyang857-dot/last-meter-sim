# Real-camera AprilTag test

Scripts to measure AprilTag (36h11) detection rate and distance error with a real camera under real lighting.

1. Print `../worlds/textures/tag36h11_00.png` and a 9 × 6 OpenCV chessboard at actual size; measure the tag and square sizes.
2. Calibrate the camera (press Space to keep a view, Q to finish; 15+ views):
   ```bash
   ../.venv/bin/python calibrate.py --cols 9 --rows 6 --square 0.025
   ```
3. Measure each condition (30 frames each, appended to `measurements.csv`), e.g. 0.5 / 1.0 / 1.5 m × 0° / 30° × bright / dim:
   ```bash
   ../.venv/bin/python measure.py --distance 0.5 --angle 0 --light bright --tag-size 0.12
   ```
4. Build the report (`report.md`, `accuracy.png`):
   ```bash
   ../.venv/bin/python report.py
   ```
