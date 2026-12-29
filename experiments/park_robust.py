"""B3 under degraded conditions: how parking accuracy falls when the robot's map and timing are not ideal.

Same 20 drop poses as nav_park.py, repeated at each level. Map error: every wall and fixture is misplaced in the
robot's map by up to +-E cm. The degraded levels also use 150 ms command latency and a track width that is 10 % off.

Run:  .venv/bin/python experiments/park_robust.py [--skip-runs]
"""
import json
import math
import os
import random
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from lastmeter import arena as A  # noqa: E402
from experiments.nav_park import OFF_ARENA, OUT, RAW  # noqa: E402
from experiments.pool import run_all  # noqa: E402

LEVELS = [("ideal", 0, 0, 1.0), ("latency_track", 0, 150, 1.1), ("map2", 2, 150, 1.1), ("map4", 4, 150, 1.1),
          ("map6", 6, 150, 1.1)]
N = int(os.environ.get("LM_N", 20))


def main(skip):
    bay = A.PARK_BAY
    jobs, table, summary = [], [], {}
    for name, err, lat_ms, track in LEVELS:
        rng = random.Random(11)
        for i in range(N):
            dl, da, dyaw = rng.uniform(-0.15, 0.15), rng.uniform(-0.15, 0.15), rng.uniform(-10, 10)
            pose = [bay.x - 1.0 + da, bay.y + dl, bay.yaw + math.radians(dyaw)]
            jobs.append((RAW / f"parkrob_{name}_{i:02d}.json", {
                "LM_MODE": "park", "LM_QUIT_AFTER": "80", "LM_SCENE": json.dumps({**OFF_ARENA, "AGV": pose}),
                "LM_MAP_ERR_CM": str(err), "LM_LATENCY_MS": str(lat_ms), "LM_TRACK_SCALE": str(track),
                "LM_DISTURB_SEED": str(100 + i)}))
    if not skip:
        run_all(jobs)
    for name, err, lat_ms, track in LEVELS:
        files = [RAW / f"parkrob_{name}_{i:02d}.json" for i in range(N)]
        rows = [json.loads(f.read_text()) if f.exists() else None for f in files]
        done = [r for r in rows if r]
        lat = np.abs([r["lateral_cm"] for r in done])
        hd = np.abs([r["heading_deg"] for r in done])
        rms = float(np.sqrt(np.mean(np.square(lat))))
        table.append(f"| ±{err} cm | {lat_ms} ms | {100 * (track - 1):+.0f} % | {rms:.2f} | {lat.max():.2f} | {hd.max():.2f} | "
                     f"{sum(r['score'] == 20 for r in done)}/{len(rows)} | {np.mean([r['score'] for r in done]):.1f} | "
                     f"{sum(r.get('attempts', 1) > 1 for r in done)} |")
        summary[name] = rows
        print(name, table[-1], flush=True)
    lines = ["# Parking with an imperfect map, latency and slip calibration (simulation, B3)", "",
             f"{N} trials per level, same drop poses (±15 cm, ±10°). LiDAR noise is 3 cm in every level.", "",
             "| Map error | Command latency | Track width error | Lateral RMS (cm) | Lateral max (cm) | Heading max (°) | "
             "Full score | Mean score | Retries |",
             "|---|---|---|---|---|---|---|---|---|", *table, "",
             "The lateral margin is 5.5 cm per side. A wrong map shifts the robot's estimate and its self-check by the same "
             "amount, so the retry cannot catch it: the arena must be measured, or the bay itself must be seen.", "",
             "## Limits", "",
             "Map errors are drawn uniformly and independently for each wall and fixture; walls stay straight and parallel. "
             "Uneven floor, camera use and changing slip are not modelled."]
    (OUT / "data" / "park_robust_summary.json").write_text(json.dumps(summary, indent=1))
    (OUT / "park_robust_table.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main("--skip-runs" in sys.argv)
