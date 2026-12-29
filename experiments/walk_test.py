"""Moving box at walking speed (B2): the full mission on random scenes with the box pushed at 0.8-1.2 m/s.

Run:  .venv/bin/python experiments/walk_test.py [N] [seed] [--skip-runs]
"""
import json
import random
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from experiments.mission_test import OUT, RAW, scene, score  # noqa: E402
from experiments.pool import run_all  # noqa: E402


def mission_env(sc, ref, **extra):
    return dict(LM_MODE="mission", LM_REFEREE_OUT=str(ref), LM_QUIT_AFTER="300", LM_CARD=str(sc["card"]),
                LM_ITEMS=json.dumps(sc["items"]), LM_SCENE=json.dumps(sc["scene"]), LM_MOVER=json.dumps(sc["mover"]), **extra)


def main(n, seed, skip):
    rng = random.Random(seed)
    scenes = []
    for _ in range(n):
        sc = scene(rng)
        sc["mover"]["speed"] = rng.uniform(0.8, 1.2)
        scenes.append(sc)
    tags = [f"walk{seed}_{i:02d}" for i in range(n)]
    if not skip:
        run_all([(RAW / f"{t}.json", mission_env(sc, RAW / f"{t}_referee.json")) for t, sc in zip(tags, scenes)])
    rows = []
    for t, sc in zip(tags, scenes):
        if not (RAW / f"{t}.json").exists():
            print(t, "MISSING")
            continue
        r, ref = json.loads((RAW / f"{t}.json").read_text()), json.loads((RAW / f"{t}_referee.json").read_text())
        s, pen, end = score(sc, r, ref)
        rows.append({"tag": t, "speed": sc["mover"]["speed"], "total": sum(s.values()) - pen, "time_s": end,
                     "pushed": ref["mover_started_at"] is not None, "mover_contacts": ref["contacts_by"].get("MOVER", 0),
                     "contacts": ref["contacts"], "clearance_cm": 100 * ref["min_clearance"], "backoffs": r["backoffs"]})
        if rows[-1]["total"] < 100:
            print(rows[-1], ref["contacts_by"])
    cl = [r["clearance_cm"] for r in rows]
    lines = ["# Moving obstacle at walking speed (simulation, B2)", "",
             f"{n} random scenes (seed {seed}), the box pushed across the card-view → pickup leg at 0.8–1.2 m/s when the robot "
             "comes within 2 m of the crossing point; stop, wait or back off.", "",
             "| Measure | Value |", "|---|---|",
             f"| Runs finished | {len(rows)}/{n} |",
             f"| Box actually pushed | {sum(r['pushed'] for r in rows)}/{n} |",
             f"| Runs without contact with the moving box | {sum(r['mover_contacts'] == 0 for r in rows)}/{n} |",
             f"| Contacts with any box (total) | {sum(r['contacts'] for r in rows)} |",
             f"| Minimum clearance (cm), min / mean | {min(cl):.1f} / {np.mean(cl):.1f} |",
             f"| Runs with a back-off | {sum(r['backoffs'] > 0 for r in rows)}/{n} |",
             f"| Full score (100) | {sum(r['total'] == 100 for r in rows)}/{n}, mean {np.mean([r['total'] for r in rows]):.1f} |",
             f"| Mission time (s), mean / max | {np.mean([r['time_s'] for r in rows]):.0f} / {max(r['time_s'] for r in rows):.0f} |"]
    if seed != 5:           # seed 5 was used for tuning, so it never becomes the published table
        (OUT / "data" / "walk_summary.json").write_text(json.dumps(rows, indent=1))
        (OUT / "walk_table.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    a = [int(x) for x in sys.argv[1:] if not x.startswith("--")]
    main(a[0] if a else 20, a[1] if len(a) > 1 else 3002, "--skip-runs" in sys.argv)
