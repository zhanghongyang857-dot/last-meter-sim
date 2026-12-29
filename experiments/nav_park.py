"""Navigation stop accuracy and precise parking (B3).

nav:  3 pickups x 2 drop-offs x 2 start placements (the robot is dropped anywhere in the start zone
      with up to +-15 deg heading; it only assumes it is at the start-zone centre).
park: 20 trials; the robot is dropped within +-15 cm and +-10 deg of the pre-park point and only
      assumes it is exactly there.

Run:  .venv/bin/python experiments/nav_park.py [nav|park|all] [--skip-runs]
"""
import json
import math
import os
import random
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from lastmeter import arena as A  # noqa: E402

RAW = ROOT / "results" / "raw"
OUT = ROOT / "results"
OFF_ARENA = {"OBS_0": [10, 0], "OBS_1": [10, 1], "OBS_2": [10, 2], "MOVER": [10, 3]}


def run(tag, env_extra, quit_after=200):
    out = RAW / f"{tag}.json"
    env = dict(os.environ, LM_OUT=str(out), LM_QUIT_AFTER=str(quit_after), **env_extra)
    subprocess.run([str(ROOT / "tools" / "run_batch.sh"), "", "400"], env=env,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return json.loads(out.read_text()) if out.exists() else None


def nav(skip):
    rng = random.Random(7)
    rows = []
    for k in range(3):
        for j in range(2):
            for s in range(2):
                dx, dy = rng.uniform(-0.25, 0.25), rng.uniform(-0.25, 0.25)
                dyaw = math.radians(rng.uniform(-15, 15))
                pose = [A.START.x + dx, A.START.y + dy, A.START.yaw + dyaw]
                tag = f"nav_p{k}_d{j}_s{s}"
                env = {"LM_MODE": "nav", "LM_PICKUP": str(k), "LM_DROPOFF": str(j),
                       "LM_SCENE": json.dumps({**OFF_ARENA, "AGV": pose})}
                r = json.loads((RAW / f"{tag}.json").read_text()) if skip else run(tag, env)
                r["start_offset"] = [dx, dy, math.degrees(dyaw)]
                rows.append(r)
    stops = [s for r in rows for s in r["stops"]]
    ce = np.array([s["centre_error_cm"] for s in stops])
    he = np.array([s["heading_error_deg"] for s in stops])
    ee = np.array([s["estimate_error_cm"] for s in stops])
    inside = sum(s["footprint_inside"] for s in stops)
    lines = ["# Navigation stop accuracy (simulation)", "",
             f"{len(rows)} missions (start -> card view -> pickup -> drop-off), {len(stops)} stops. "
             "A* on a 5 cm grid (robot inflated 0.33 m), pure pursuit at up to 0.5 m/s, turn on the spot to the stop heading. "
             "The robot is dropped anywhere within ±25 cm / ±15° of the start-zone centre and only assumes it is at the centre.", "",
             "| Measure | Mean | Max |", "|---|---|---|",
             f"| Distance from box centre (cm) | {ce.mean():.1f} | {ce.max():.1f} |",
             f"| Heading error at stop (°) | {he.mean():.1f} | {he.max():.1f} |",
             f"| Localisation error at stop (cm) | {ee.mean():.2f} | {ee.max():.2f} |",
             "", f"Footprint fully inside the 70 × 70 cm box: **{inside}/{len(stops)}** stops "
             f"(arrived {sum(s['arrived'] for s in stops)}/{len(stops)}). "
             f"Mission time: mean {np.mean([r['duration_s'] for r in rows]):.0f} s.",
             "", "Obstacles are removed in this test; avoidance is tested separately (avoid_table.md).",
             "", "## Limits", "",
             "Localisation here is nearly perfect (about 1 mm) because the simulated map is exact and the arena is small "
             "and wall-rich; the stop error is therefore set by the controller tolerances (4 cm, 1.5°), not by sensing. "
             "On the real robot the localisation error will be larger (see B1 limits), so the 10 cm margin in the "
             "70 × 70 cm box is what we rely on."]
    (OUT / "data" / "nav_summary.json").write_text(json.dumps(rows, indent=2))
    (OUT / "nav_table.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


def park(skip):
    rng = random.Random(11)
    bay = A.PARK_BAY
    rows = []
    for i in range(20):
        dl, da = rng.uniform(-0.15, 0.15), rng.uniform(-0.15, 0.15)
        dyaw = rng.uniform(-10, 10)
        pose = [bay.x - 1.0 + da, bay.y + dl, bay.yaw + math.radians(dyaw)]
        tag = f"park_{i:02d}"
        env = {"LM_MODE": "park", "LM_SCENE": json.dumps({**OFF_ARENA, "AGV": pose})}
        r = json.loads((RAW / f"{tag}.json").read_text()) if skip else run(tag, env, quit_after=150)
        r["drop_error"] = {"lateral_cm": 100 * dl, "along_cm": 100 * da, "yaw_deg": dyaw}
        rows.append(r)
    lat = np.array([r["lateral_cm"] for r in rows])
    alo = np.array([r["along_cm"] for r in rows])
    hd = np.array([r["heading_deg"] for r in rows])
    sc = np.array([r["score"] for r in rows])
    full = int((sc == 20).sum())
    lines = ["# Precise parking (simulation, B3)", "",
             "20 trials. The robot is dropped within ±15 cm and ±10° of the pre-park point (1 m before the bay) and only "
             "assumes it is exactly there; it relocalises with ICP, aligns, enters at 0.1 m/s with lateral/heading feedback, "
             "re-checks heading, and backs out to retry if the lateral error exceeds 3 cm (max 2 attempts). "
             "Scored with the rules: all four wheels inside the 60 × 80 cm bay = 20, minus 5 per wheel on/over the line, "
             "minus 5 if heading error > 15°.", "",
             "| Measure | Mean | Std | Max abs |", "|---|---|---|---|",
             f"| Lateral error (cm) | {lat.mean():+.2f} | {lat.std():.2f} | {np.abs(lat).max():.2f} |",
             f"| Along-bay error (cm) | {alo.mean():+.2f} | {alo.std():.2f} | {np.abs(alo).max():.2f} |",
             f"| Heading error (°) | {hd.mean():+.2f} | {hd.std():.2f} | {np.abs(hd).max():.2f} |",
             "", f"Full score (20/20): **{full}/20** trials; mean score {sc.mean():.1f}. "
             f"Retries used: {sum(r.get('attempts', 1) > 1 for r in rows)}/20. "
             f"Mean time from pre-park to parked: {np.mean([r['duration_s'] for r in rows]):.0f} s.",
             "", "Lateral margin per side is 5.5 cm (bay 60 cm, wheel track outer width 49 cm).",
             "", "## Limits", "",
             "This is a best case: localisation in simulation is accurate to about 1 mm, so the result shows that the "
             "staged controller itself converges well inside the margin, not what the real robot will achieve. "
             "On the real robot the error budget is dominated by localisation (expected a few cm from LiDAR on the real "
             "floor), which is why the controller re-checks and backs out to retry above 3 cm, and why we plan to add the "
             "bay's own markings (camera) for the final centimetres if the official bay has them."]
    (OUT / "data" / "park_summary.json").write_text(json.dumps(rows, indent=2))
    (OUT / "park_table.md").write_text("\n".join(lines) + "\n")
    plot_park(rows)
    print("\n".join(lines))


def plot_park(rows):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(5.5, 4.5))
    lat = [r["lateral_cm"] for r in rows]
    hd = [r["heading_deg"] for r in rows]
    ax.scatter(lat, hd, c=["C2" if r["score"] == 20 else "C3" for r in rows], s=25)
    ax.axvspan(-5.5, 5.5, color="C2", alpha=0.08, label="lateral margin ±5.5 cm")
    ax.axvline(-3, ls="--", lw=0.8, color="k")
    ax.axvline(3, ls="--", lw=0.8, color="k", label="retry threshold ±3 cm")
    ax.set_xlabel("final lateral error (cm)")
    ax.set_ylabel("final heading error (°)")
    ax.set_title("Parking: 20 trials (green = full score)")
    ax.set_xlim(-6.5, 6.5)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT / "park_errors.png", dpi=150)


if __name__ == "__main__":
    RAW.mkdir(parents=True, exist_ok=True)
    which = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith("--") else "all"
    skip = "--skip-runs" in sys.argv
    if which in ("park", "all"):
        park(skip)
    if which in ("nav", "all"):
        nav(skip)
