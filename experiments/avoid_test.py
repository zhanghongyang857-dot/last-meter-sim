"""Obstacle avoidance: static boxes (item 5) and a box pushed across the path (item 6).

static: 10 missions, 2-3 boxes placed at random in the obstacle zone (at least 0.8 m apart).
moving: 10 missions, the referee pushes the moving box across the card-view -> pickup leg at
        0.25-0.4 m/s once the robot comes within 2 m of the crossing point (direction random).
Contacts and clearance are measured by the referee from ground truth.

Run:  .venv/bin/python experiments/avoid_test.py [static|moving|all] [--skip-runs]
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


def place_boxes(rng, n, region):
    x0, x1, y0, y1 = region
    pts = []
    while len(pts) < n:
        p = (rng.uniform(x0, x1), rng.uniform(y0, y1))
        if all(math.hypot(p[0] - q[0], p[1] - q[1]) > 0.8 for q in pts):
            pts.append(p)
    return pts


def run(tag, env_extra):
    out, ref = RAW / f"{tag}.json", RAW / f"{tag}_referee.json"
    env = dict(os.environ, LM_MODE="avoid", LM_OUT=str(out), LM_REFEREE_OUT=str(ref), LM_QUIT_AFTER="200",
               **env_extra)
    subprocess.run([str(ROOT / "tools" / "run_batch.sh"), "", "600"], env=env,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return load(tag)


def load(tag):
    r = json.loads((RAW / f"{tag}.json").read_text())
    r["referee"] = json.loads((RAW / f"{tag}_referee.json").read_text())
    r.pop("mapped_obstacle_cells", None)
    return r


def scenarios(kind):
    rng = random.Random(21 if kind == "static" else 33)
    oz = A.OBSTACLE_ZONE
    zone = (oz.x - oz.sx / 2 + 0.2, oz.x + oz.sx / 2 - 0.2, oz.y - oz.sy / 2 + 0.2, oz.y + oz.sy / 2 - 0.2)
    for i in range(10):
        k, j = rng.randrange(3), rng.randrange(2)
        if kind == "static":
            boxes = place_boxes(rng, rng.choice([2, 3]), zone)
            scene = {f"OBS_{n}": [10, n] for n in range(3)}
            scene.update({f"OBS_{n}": list(p) for n, p in enumerate(boxes)})
            scene["MOVER"] = [10, 3]
            yield f"avoid_static_{i:02d}", {"LM_PICKUP": str(k), "LM_DROPOFF": str(j), "LM_SCENE": json.dumps(scene)}, {}
        else:
            boxes = place_boxes(rng, 2, (0.6, zone[1], zone[2], zone[3]))
            scene = {"OBS_0": list(boxes[0]), "OBS_1": list(boxes[1]), "OBS_2": [10, 2], "MOVER": [10, 3]}
            a, b = (A.CARD_VIEW.x, A.CARD_VIEW.y), (A.PICKUPS[k].x, A.PICKUPS[k].y)
            s = rng.uniform(0.35, 0.6)
            cx, cy = a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1])
            d = math.atan2(b[1] - a[1], b[0] - a[0]) + math.pi / 2       # perpendicular to the leg
            side = rng.choice([-1, 1])
            fr = [cx + side * 1.2 * math.cos(d), cy + side * 1.2 * math.sin(d)]
            to = [cx - side * 1.2 * math.cos(d), cy - side * 1.2 * math.sin(d)]
            speed = rng.uniform(0.25, 0.4)
            # "after": only once the robot has left the card view (it arrives there after ~9 s)
            mover = {"from": fr, "to": to, "speed": speed, "trigger": 2.0, "after": 12.0}
            yield f"avoid_moving_{i:02d}", {"LM_PICKUP": str(k), "LM_DROPOFF": str(j), "LM_SCENE": json.dumps(scene),
                                            "LM_MOVER": json.dumps(mover)}, {"mover_speed": speed}


def report(kind, rows):
    contacts = np.array([r["referee"]["contacts"] for r in rows])
    clear = np.array([r["referee"]["min_clearance"] for r in rows]) * 100
    arrived = sum(all(s["arrived"] for s in r["stops"]) for r in rows)
    inside = sum(all(s["footprint_inside"] for s in r["stops"]) for r in rows)
    dur = np.array([r["duration_s"] for r in rows])
    if kind == "static":
        score = np.maximum(0, 10 - 5 * contacts)
        crit = "item 5: 10 with no contact, minus 5 per contact"
    else:
        score = np.where(contacts == 0, 10, 0)
        started = sum(r["referee"]["mover_started_at"] is not None for r in rows)
        engaged = sum(any(e["event"] == "STOP" and e.get("reason") == "moving obstacle"
                          and r["referee"]["mover_started_at"] is not None and e["t"] >= r["referee"]["mover_started_at"]
                          for e in r["events"]) for r in rows)
        crit = (f"item 6: 10 if the robot stops or detours without contact (box pushed in {started}/{len(rows)} runs; "
                f"robot stopped for the moving box in {engaged}/{len(rows)})")
    lines = [f"## {'Static obstacles' if kind == 'static' else 'Moving obstacle'}", "",
             f"{len(rows)} missions (start -> card view -> pickup -> drop-off). Scoring: {crit}.", "",
             "| Measure | Value |", "|---|---|",
             f"| Missions completed (all 3 stops reached) | {arrived}/{len(rows)} |",
             f"| All stops inside the 70 × 70 cm boxes | {inside}/{len(rows)} |",
             f"| Contacts (total) | {int(contacts.sum())} |",
             f"| Minimum clearance to any box (cm), min / mean | {clear.min():.1f} / {clear.mean():.1f} |",
             f"| Mission time (s), mean / max | {dur.mean():.0f} / {dur.max():.0f} |",
             f"| Stops (waits), mean per mission | {np.mean([r['stop_events'] for r in rows]):.1f} |",
             f"| Score | {score.mean():.1f} / 10 mean, full marks in {int((score == 10).sum())}/{len(rows)} |", ""]
    return lines


def main(which, skip):
    RAW.mkdir(parents=True, exist_ok=True)
    out = ["# Obstacle avoidance (simulation)", "",
           "Static boxes are detected as LiDAR points that do not belong to the known map, clustered, tracked, and "
           "added to the planner's map (A* replans); a box whose cluster moves faster than 0.08 m/s is treated as "
           "moving and the robot stops until its predicted path is clear. Independently, anything in the driving "
           "corridor closer than the B2 stopping distance stops the robot. Speed is limited to 0.35 m/s in and near "
           "the obstacle zone.", ""]
    summary = {}
    for kind in (["static", "moving"] if which == "all" else [which]):
        rows = []
        for tag, env, extra in scenarios(kind):
            r = load(tag) if skip else run(tag, env)
            r.update(extra)
            r["tag"] = tag
            rows.append(r)
        summary[kind] = rows
        out += report(kind, rows)
    out += ["## Limits", "",
            "Boxes in simulation are perfect rectangles with no people, legs or reflective surfaces around them, and the "
            "moving box follows a straight scripted path at constant speed. The referee's pushed box in the final may "
            "start, stop or change speed; the stop-and-wait rule does not rely on constant speed, but the detection "
            "threshold (0.08 m/s) and the 1.5 s prediction horizon are tuned on this simulation only."]
    (OUT / "data" / f"avoid_summary_{which}.json").write_text(json.dumps(summary, indent=2, default=str))
    (OUT / f"avoid_table{'' if which == 'all' else '_' + which}.md").write_text("\n".join(out) + "\n")
    print("\n".join(out))


if __name__ == "__main__":
    which = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith("--") else "all"
    main(which, "--skip-runs" in sys.argv)
