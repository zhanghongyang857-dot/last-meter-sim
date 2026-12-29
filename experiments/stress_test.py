"""Full mission with everything wrong at once, in rising levels: where do points get lost, and which part fails first?

Run:  .venv/bin/python experiments/stress_test.py [N per level] [seed] [levels, e.g. 0,2,3] [--skip-runs] [--tag=name]
"""
import json
import math
import random
import sys
from collections import Counter
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from experiments.mission_test import OUT, RAW, scene, score  # noqa: E402
from experiments.pool import run_all  # noqa: E402
from experiments.walk_test import mission_env  # noqa: E402

# level: map error (cm), latency (ms), track error, drifting slip, LiDAR points lost, light [gain, cast, noise]
LEVELS = {0: (0, 0, 1.0, 0.0, 0.0, None), 1: (1, 80, 1.05, 0.05, 0.05, [0.7, 0.10, 4]),
          2: (2, 150, 1.10, 0.10, 0.10, [0.45, 0.20, 8]), 3: (4, 250, 1.15, 0.15, 0.25, [0.30, 0.30, 12]),
          4: (6, 350, 1.20, 0.20, 0.40, [0.20, 0.40, 16]), 5: (8, 500, 1.25, 0.25, 0.50, [0.12, 0.50, 20]),
          6: (12, 700, 1.35, 0.35, 0.65, [0.06, 0.60, 25])}
SEED = 3005      # not used while tuning (5, 3003 and 3004 were)
TUNE_SEED = 5


def irregular(sc, rng):
    """The pushed box stops part-way for 1-3 s, then half of the time goes off in another direction."""
    m = sc["mover"]
    m["halt"] = [rng.uniform(0.3, 0.7), rng.uniform(1, 3)]
    if rng.random() < 0.5:
        (fx, fy), (gx, gy) = m["from"], m["to"]
        s = m["halt"][0]
        px, py = fx + s * (gx - fx), fy + s * (gy - fy)
        d = math.atan2(gy - fy, gx - fx) + rng.choice([-1, 1]) * rng.uniform(0.6, 1.4)
        L = (1 - s) * math.hypot(gx - fx, gy - fy)
        m["turn"] = [px + L * math.cos(d), py + L * math.sin(d)]


def env_of(level, i):
    e, lat, track, slip, drop, light = LEVELS[level]
    out = {"LM_MAP_ERR_CM": str(e), "LM_LATENCY_MS": str(lat), "LM_TRACK_SCALE": str(track), "LM_SLIP": str(slip),
           "LM_LIDAR_DROP": str(drop), "LM_DISTURB_SEED": str(500 + i)}
    if light:
        out["LM_LIGHT"] = json.dumps(light)
    return out


def main(n, seed, levels, skip, name, overrides=None):
    rng = random.Random(seed)
    scenes = []
    for _ in range(n):
        sc = scene(rng)
        irregular(sc, rng)
        scenes.append(sc)
    tag = lambda lv, i: f"{name}{seed}_L{lv}_{i:02d}"  # noqa: E731
    if not skip:
        run_all([(RAW / f"{tag(lv, i)}.json", mission_env(sc, RAW / f"{tag(lv, i)}_referee.json", **env_of(lv, i)))
                 for lv in levels for i, sc in enumerate(scenes)])
    summary, table = {}, []
    for lv in levels:
        rows = []
        for i, sc in enumerate(scenes):
            f = RAW / f"{tag(lv, i)}.json"
            if not f.exists():            # crashed or never finished: counts as zero
                rows.append({"tag": tag(lv, i), "total": 0, "lost": ["no result"], "contacts": 0, "time_s": 300})
                continue
            r, ref = json.loads(f.read_text()), json.loads((RAW / f"{tag(lv, i)}_referee.json").read_text())
            s, pen, end = score(sc, r, ref)
            full = {"1": 5, "2": 10, "3": 10, "4": 15, "5": 10, "6": 10, "7": 15, "8": 5, "9": 20}
            rows.append({"tag": f.stem, "total": sum(s.values()) - pen, "contacts": ref["contacts"], "time_s": end,
                         "lost": [f"{k} -{full[k[0]] - v}" for k, v in s.items() if v < full[k[0]]],
                         "status": r["status"], "card": r["result"].get("card"), "item": r["result"].get("item"),
                         "contacts_by": ref["contacts_by"], "backoffs": r["backoffs"],
                         "false_alarms": [a["kind"] for a in r["result"].get("record", {}).get("anomalies", [])]})
        t = np.array([r["total"] for r in rows])
        lost = Counter(x.rsplit(" -", 1)[0] for r in rows for x in r["lost"])
        e, lat, track, slip, drop, light = LEVELS[lv]
        cond = f"±{e} cm | {lat} ms | {100 * (track - 1):.0f} % + ±{100 * slip:.0f} % | {100 * drop:.0f} % | " + (
            f"{100 * light[0]:.0f} %, ±{100 * light[1]:.0f} %" if light else "even")
        table.append(f"| {lv} | {cond} | {t.mean():.1f} | {t.min():.0f} | {(t == 100).sum()}/{n} | {sum(r['contacts'] for r in rows)} | "
                     f"{', '.join(f'{k} ({v})' for k, v in lost.most_common(4)) or '–'} |")
        summary[lv] = rows
        print(table[-1])
        for r in rows:
            if r["total"] < 100 or r.get("false_alarms"):
                print("   ", r["tag"], r["total"], r["lost"], r.get("contacts_by"), round(r["time_s"]), r.get("item"), r.get("false_alarms"))
    if seed not in (TUNE_SEED,) and not overrides:
        (OUT / "data" / f"{name}_summary.json").write_text(json.dumps(summary, indent=1))
        lines = ["# Full mission with combined disturbances (simulation)", "",
                 f"{n} random scenes per level (seed {seed}, not used for tuning), same scenes at every level. In all levels the pushed "
                 "box stops part-way and then goes on, half of the time in another direction.", "",
                 "| Level | Map error | Latency | Track width error + drifting slip | LiDAR points lost | Light: brightness, colour cast | "
                 "Mean score | Lowest | Full score | Contacts | Points lost in (runs) |", "|" + "---|" * 11, *table, "",
                 "## Limits", "", "The disturbances are models: slip is applied to the encoder readings, light to the camera image. "
                 "Uneven floor, glare and motion blur are not modelled."]
        (OUT / f"{name}_table.md").write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    a = [x for x in sys.argv[1:] if not x.startswith("--")]
    nm = next((x[6:] for x in sys.argv if x.startswith("--tag=")), "stress")
    main(int(a[0]) if a else 20, int(a[1]) if len(a) > 1 else SEED,
         [int(x) for x in a[2].split(",")] if len(a) > 2 else list(LEVELS), "--skip-runs" in sys.argv, nm)
