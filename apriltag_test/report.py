"""Summarise measurements.csv into report.md and accuracy.png (then print report.md to PDF)."""
import csv
from collections import defaultdict
from pathlib import Path

import numpy as np

rows = list(csv.DictReader(open("measurements.csv")))
groups = defaultdict(list)
for r in rows:
    groups[(r["light"], float(r["angle_deg"]), float(r["true_distance_m"]))].append(r)
lines = ["# AprilTag accuracy with a real webcam", "",
         f"{len(rows)} frames, {len(groups)} conditions. Calibrated camera (calib.json); distance from solvePnP.", "",
         "| Light | Angle (°) | True distance (m) | Frames | Detection rate | Mean error (cm) | Max error (cm) | Std (cm) |",
         "|---|---|---|---|---|---|---|---|"]
plot = defaultdict(list)
for (light, ang, d), rs in sorted(groups.items()):
    est = np.array([float(r["est_distance_m"]) for r in rs if r["est_distance_m"]])
    rate = len(est) / len(rs)
    if len(est):
        err = (est - d) * 100
        lines.append(f"| {light} | {ang:g} | {d:g} | {len(rs)} | {rate:.0%} | {err.mean():+.1f} | {np.abs(err).max():.1f} | {err.std():.1f} |")
        plot[(light, ang)].append((d, err.mean(), err.std()))
    else:
        lines.append(f"| {light} | {ang:g} | {d:g} | {len(rs)} | 0% | — | — | — |")
Path("report.md").write_text("\n".join(lines) + "\n")
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
fig, ax = plt.subplots(figsize=(6, 4))
for (light, ang), pts in sorted(plot.items()):
    pts.sort()
    d, m, s = zip(*pts)
    ax.errorbar(d, m, yerr=s, marker="o", capsize=3, label=f"{light}, {ang:g}°")
ax.axhline(0, color="k", lw=0.8)
ax.set_xlabel("true distance (m)")
ax.set_ylabel("distance error (cm)")
ax.set_title("AprilTag ranging error, real webcam")
ax.legend(fontsize=8)
ax.grid(alpha=0.3)
fig.tight_layout()
fig.savefig("accuracy.png", dpi=150)
print(Path("report.md").read_text())
