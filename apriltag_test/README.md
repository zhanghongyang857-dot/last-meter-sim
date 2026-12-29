# Real-camera AprilTag test

Measures AprilTag (36h11) detection rate, distance error and box-colour recognition with a real camera under real lighting, using the same functions as the robot (`lastmeter/vision.py`).

1. Print `print_me.pdf` at 100 % (`make_print.py` makes it): a chessboard, tag 0 and three coloured item tags.
2. Run the guided test. It calibrates the camera, then steps through 18 conditions (3 lights × 2 angles × 3 distances, 30 frames each) and writes `report.md` and `accuracy.png`. It continues where it stopped.
   ```bash
   ../.venv/bin/python guided.py --colour
   ```

`calibrate.py`, `measure.py` and `report.py` are the single steps, for other distances or cameras.
