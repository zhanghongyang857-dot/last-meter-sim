"""Stop-and-wait vs predictive yielding for the box pushed across the path.

Same scenes (10 by default) for both policies (seed 44): the box is pushed across the card-view -> pickup leg at
0.25-0.4 m/s once the robot is within 2 m of the crossing point, plus two static boxes. "wait" is the
policy used everywhere else (stop while the box's predicted path is near ours); "predict" picks the
highest speed whose 3 s roll-out keeps 0.70 m between centres (lastmeter/avoid.py). Ground truth from
the referee is used only for contacts and clearance.

Metric: time of the card-view -> pickup leg (the one the box crosses), paired by scene.

With --walk: the box is pushed at walking speed (0.8-1.2 m/s, the B2 wording) and only the default
stop-and-wait policy is run; the table goes to results/walk_nov_table.md.

Runs whose logs already exist are not repeated (delete results/raw/yield_* to start over).

Run:  .venv/bin/python experiments/yield_test.py [N] [--walk] [--skip-runs]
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
from experiments.avoid_test import place_boxes  # noqa: E402

RAW = ROOT / "results" / "raw"
OUT = ROOT / "results"
POLICIES = ("wait", "predict")


def seg_dist(p, a, b):
    p, a, b = np.asarray(p), np.asarray(a), np.asarray(b)
    t = np.clip(np.dot(p - a, b - a) / np.dot(b - a, b - a), 0.0, 1.0)
    return float(np.linalg.norm(p - (a + t * (b - a))))


def scenes(n, speed=(0.25, 0.4), seed=44):
    rng = random.Random(seed)
    oz = A.OBSTACLE_ZONE
    zone = (oz.x - oz.sx / 2 + 0.2, oz.x + oz.sx / 2 - 0.2, oz.y - oz.sy / 2 + 0.2, oz.y + oz.sy / 2 - 0.2)
    for i in range(n):
        k, j = rng.randrange(3), rng.randrange(2)
        boxes = place_boxes(rng, 2, (0.6, zone[1], zone[2], zone[3]))
        scene = {"OBS_0": list(boxes[0]), "OBS_1": list(boxes[1]), "OBS_2": [10, 2], "MOVER": [10, 3]}
        a, b = (A.CARD_VIEW.x, A.CARD_VIEW.y), (A.PICKUPS[k].x, A.PICKUPS[k].y)
        while True:   # the referee would not push the box through a static box: redraw if it would
            s = rng.uniform(0.35, 0.6)
            cx, cy = a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1])
            d = math.atan2(b[1] - a[1], b[0] - a[0]) + math.pi / 2
            side = rng.choice([-1, 1])
            mover = {"from": [cx + side * 1.2 * math.cos(d), cy + side * 1.2 * math.sin(d)],
                     "to": [cx - side * 1.2 * math.cos(d), cy - side * 1.2 * math.sin(d)],
                     "speed": rng.uniform(*speed), "trigger": 2.0, "after": 12.0}
            if min(seg_dist(p, mover["from"], mover["to"]) for p in boxes) > 0.3:
                break
        yield i, {"LM_PICKUP": str(k), "LM_DROPOFF": str(j), "LM_SCENE": json.dumps(scene),
                  "LM_MOVER": json.dumps(mover)}


def run(tag, env_extra):
    out, ref = RAW / f"{tag}.json", RAW / f"{tag}_referee.json"
    env = dict(os.environ, LM_MODE="avoid", LM_OUT=str(out), LM_REFEREE_OUT=str(ref), LM_QUIT_AFTER="200",
               **env_extra)
    for _ in range(3):   # Webots occasionally hangs at start-up; a normal run takes 30-90 s
        subprocess.run([str(ROOT / "tools" / "run_batch.sh"), "", "240"], env=env,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        if ref.exists() and out.exists():
            return


def load(tag):
    r = json.loads((RAW / f"{tag}.json").read_text())
    r["referee"] = json.loads((RAW / f"{tag}_referee.json").read_text())
    r.pop("mapped_obstacle_cells", None)
    return r


def waited(r):
    return sum(e.get("waited", 0.0) for e in r["events"] if e["event"] == "RESUME")


def walk(n, skip):
    """B2 check: the box pushed at walking speed, default stop-and-wait policy."""
    rows = []
    for i, env in scenes(n, speed=(0.8, 1.2), seed=55):
        tag = f"yield_walk_wait_{i:02d}"
        if not skip and not (RAW / f"{tag}_referee.json").exists():
            run(tag, dict(env, LM_MOVER_POLICY="wait"))
        r = load(tag)
        ref = r["referee"]
        rows.append({"scene": i, "speed": json.loads(env["LM_MOVER"])["speed"], "contacts": ref["contacts"],
                     "contacts_by": ref.get("contacts_by", {}), "clear_cm": 100 * ref["min_clearance"],
                     "mover_started": ref.get("mover_started_at") is not None,
                     "arrived": all(s["arrived"] for s in r["stops"]),
                     "engaged": any(e["event"] == "STOP" and e.get("reason") == "moving obstacle" for e in r["events"]),
                     "leg_s": r["stops"][1]["time"] - r["stops"][0]["time"]})
        print("walk", i, rows[-1]["contacts"], round(rows[-1]["clear_cm"], 1))
    mover_hits = sum(r["contacts_by"].get("MOVER", 0) for r in rows)
    lines = ["# Moving obstacle at walking speed (simulation, B2)", "",
             f"{n} scenes, the box pushed across the card-view → pickup leg at 0.8–1.2 m/s (walking speed, as in B2) "
             "when the robot comes within 2 m of the crossing point; default stop-and-wait policy.", "",
             "| Measure | Value |", "|---|---|",
             f"| Box actually pushed | {sum(r['mover_started'] for r in rows)}/{n} |",
             f"| Robot stopped for the moving box | {sum(r['engaged'] for r in rows)}/{n} |",
             f"| Contacts with the moving box / with any box | {mover_hits} / {sum(r['contacts'] for r in rows)} |",
             f"| Minimum clearance to any box (cm), min / mean | {min(r['clear_cm'] for r in rows):.1f} / "
             f"{np.mean([r['clear_cm'] for r in rows]):.1f} |",
             f"| Missions completed | {sum(r['arrived'] for r in rows)}/{n} |",
             f"| Leg time card view → pickup (s), mean | {np.mean([r['leg_s'] for r in rows]):.1f} |", ""]
    (OUT / "data" / "walk_nov_summary.json").write_text(json.dumps(rows, indent=1))
    (OUT / "walk_nov_table.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


def main(n, skip):
    RAW.mkdir(parents=True, exist_ok=True)
    rows = []
    for i, env in scenes(n):
        row = {"scene": i}
        for pol in POLICIES:
            tag = f"yield_{pol}_{i:02d}"
            if not skip and not (RAW / f"{tag}_referee.json").exists():
                run(tag, dict(env, LM_MOVER_POLICY=pol))
            r = load(tag)
            ref = r["referee"]
            row[pol] = {"leg_s": r["stops"][1]["time"] - r["stops"][0]["time"],
                        "mission_s": r["duration_s"],
                        "arrived": all(s["arrived"] for s in r["stops"]),
                        "inside": all(s["footprint_inside"] for s in r["stops"]),
                        "contacts": ref["contacts"], "clear_cm": 100 * ref["min_clearance"],
                        "mover_started": ref.get("mover_started_at") is not None,
                        "waited_s": waited(r), "stops": r["stop_events"], "yields": r.get("yields", 0)}
        rows.append(row)
        print(i, {p: (round(row[p]["leg_s"], 1), row[p]["contacts"]) for p in POLICIES})

    def col(p, k):
        return np.array([r[p][k] for r in rows], float)

    gain = col("wait", "leg_s") - col("predict", "leg_s")
    lines = ["# Moving obstacle: stop-and-wait vs predictive yielding (simulation)", "",
             f"{n} scenes, each run once with each policy (same box path, speed and trigger). The box is pushed across "
             "the card-view → pickup leg at 0.25–0.4 m/s when the robot comes within 2 m of the crossing point. "
             "*Wait* stops while the box's predicted path is near ours; *predict* rolls the robot along its path and "
             "the box along its tracked velocity for 3 s and drives at the highest speed (100/75/50/30/15 % of the "
             "limit) that keeps 0.70 m between centres, so it slows down and passes behind the box.", "",
             "| Measure | Stop and wait | Predictive yielding |", "|---|---|---|"]
    for label, k, fmt in [("Leg time card view → pickup (s), mean", "leg_s", "{:.1f}"),
                          ("Mission time (s), mean", "mission_s", "{:.1f}"),
                          ("Time standing still (s), mean", "waited_s", "{:.1f}"),
                          ("Full stops per run, mean", "stops", "{:.1f}"),
                          ("Slow-downs per run, mean", "yields", "{:.1f}")]:
        lines.append(f"| {label} | {fmt.format(col('wait', k).mean())} | {fmt.format(col('predict', k).mean())} |")
    for label, k in [("Contacts (total)", "contacts")]:
        lines.append(f"| {label} | {int(col('wait', k).sum())} | {int(col('predict', k).sum())} |")
    lines += [f"| Minimum clearance to any box (cm), min / mean | {col('wait', 'clear_cm').min():.1f} / "
              f"{col('wait', 'clear_cm').mean():.1f} | {col('predict', 'clear_cm').min():.1f} / "
              f"{col('predict', 'clear_cm').mean():.1f} |",
              f"| Runs completed with every stop inside its box | "
              f"{sum(r['wait']['arrived'] and r['wait']['inside'] for r in rows)}/{n} | "
              f"{sum(r['predict']['arrived'] and r['predict']['inside'] for r in rows)}/{n} |",
              f"| Box actually pushed | {sum(r['wait']['mover_started'] for r in rows)}/{n} | "
              f"{sum(r['predict']['mover_started'] for r in rows)}/{n} |", "",
              f"Paired by scene, predictive yielding saves {gain.mean():.1f} s on the crossed leg on average "
              f"(median {np.median(gain):.1f} s, range {gain.min():.1f} to {gain.max():.1f} s; faster in "
              f"{int((gain > 0.2).sum())}/{n} scenes, within ±0.2 s in {int((abs(gain) <= 0.2).sum())}, slower in "
              f"{int((gain < -0.2).sum())}).", "",
              "## Limits", "",
              "The pushed box moves in a straight line at constant speed, so its tracked velocity is a good predictor. "
              "A box that a person stops or turns makes the 3 s roll-out wrong; the robot then still has the B2 "
              "front-gap stop as the last line of defence (unchanged in both policies). Item 6 is scored on "
              "avoiding contact, not on time, so on the real robot we keep stop-and-wait as the default and switch "
              "on predictive yielding only after it is tested with a hand-pushed box."]
    (OUT / "data" / "yield_summary.json").write_text(json.dumps(rows, indent=1))
    (OUT / "yield_table.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    n = int(args[0]) if args else 10
    if "--walk" in sys.argv:
        walk(n, "--skip-runs" in sys.argv)
    else:
        main(n, "--skip-runs" in sys.argv)
