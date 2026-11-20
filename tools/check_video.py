"""Report duration and black frames of a video (used to check the demo before publishing)."""
import sys

import cv2

cap = cv2.VideoCapture(sys.argv[1])
fps = cap.get(cv2.CAP_PROP_FPS)
black, n, runs, start = 0, 0, [], None
while True:
    ok, f = cap.read()
    if not ok:
        break
    if f.mean() < 2:
        black += 1
        start = n if start is None else start
    elif start is not None:
        runs.append((start / fps, n / fps))
        start = None
    n += 1
print(f"{n} frames, {n / fps:.1f} s, black frames: {black}", "runs:", [(round(a, 1), round(b, 1)) for a, b in runs])
