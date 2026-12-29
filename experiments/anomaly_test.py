"""Delivery anomaly detection with photo proof: staged anomalies, normal deliveries and the time it costs.

normal:   30 random scenes (same generator as mission_test); the first 10 are run again with the checks off.
anomaly:  30 further random scenes, 10 for each kind: item repainted, pickup station empty, drop-off box occupied.

Run:  .venv/bin/python experiments/anomaly_test.py [--skip-runs]
"""
import json
import random
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from lastmeter import arena as A  # noqa: E402
from experiments.mission_test import scene, score  # noqa: E402
from experiments.pool import run_all  # noqa: E402
from experiments.walk_test import mission_env  # noqa: E402

RAW, OUT = ROOT / "results" / "raw", ROOT / "results"
KINDS = ["colour_mismatch", "pickup_empty", "dropoff_occupied"]
N_NORMAL, N_PAIRED, N_EACH = 30, 10, 10
SEED = 3001      # not used while tuning


def stage(kind, sc, rng):
    """Extra environment variables that create the anomaly in this scene."""
    if kind == "colour_mismatch":
        idx = sc["items"][sc["pickup"]]
        other = rng.choice([i for i in range(3) if i != idx])
        return {"LM_ITEM_COLOUR": json.dumps([idx, list(A.ITEMS[other][2])])}
    if kind == "pickup_empty":
        return {"LM_EMPTY": str(sc["pickup"])}
    dz = A.DROPOFFS[sc["dropoff"]]      # uses the third box, so the obstacle zone keeps two
    sc["scene"]["OBS_2"] = [dz.x + rng.uniform(-0.12, 0.08), dz.y + rng.uniform(-0.12, 0.12)]
    return {}


def job(tag, sc, extra):
    return RAW / f"{tag}.json", mission_env(sc, RAW / f"{tag}_referee.json",
                                            LM_PHOTO_DIR=str(RAW / f"{tag}_photos"), **extra)


def load(tag):
    r = json.loads((RAW / f"{tag}.json").read_text())
    ref = json.loads((RAW / f"{tag}_referee.json").read_text())
    return r, ref


def main(skip):
    RAW.mkdir(parents=True, exist_ok=True)
    rng = random.Random(SEED)
    plan = []                # (tag, scene, extra environment, kind or None, checks on)
    for i in range(N_NORMAL):
        sc = scene(rng)
        plan.append((f"anomaly_normal_{i:02d}_on", sc, {}, None, True))
        if i < N_PAIRED:
            plan.append((f"anomaly_normal_{i:02d}_off", sc, {"LM_ANOMALY": "0"}, None, False))
    for kind in KINDS:
        for i in range(N_EACH):
            sc = scene(rng)
            extra = stage(kind, sc, rng)
            plan.append((f"anomaly_{kind}_{i:02d}", sc, extra, kind, True))
    if not skip:
        run_all([job(tag, sc, extra) for tag, sc, extra, _, _ in plan])
    normal, staged = [], []
    for tag, sc, _, kind, on in plan:
        if not (RAW / f"{tag}.json").exists():
            print(tag, "MISSING")
            continue
        r, ref = load(tag)
        rec = r["result"].get("record", {})
        row = {"tag": tag, "found": [a["kind"] for a in rec.get("anomalies", [])],
               "photos": sum((RAW / f"{tag}_photos" / p["file"]).exists() for p in rec.get("photos", [])),
               "parked": bool(r["result"].get("park", {}).get("ok")), "contacts": ref["contacts"],
               "contacts_by": ref["contacts_by"], "time_s": r["status_log"][-1]["t"], "status": r["status"],
               "backoffs": r["backoffs"], "clearance_cm": 100 * ref["min_clearance"]}
        if kind:
            staged.append({**row, "kind": kind})
        else:
            s, pen, _ = score(sc, r, ref)
            normal.append({**row, "on": on, "total": sum(s.values()) - pen, "scores": s})
    on, off = [r for r in normal if r["on"]], [r for r in normal if not r["on"]]
    dt = np.array([a["time_s"] - b["time_s"] for a, b in zip(on, off)])    # the first 10 scenes
    false_alarms = sum(len(r["found"]) for r in on)
    lines = ["# Delivery anomaly detection with photo proof (simulation)", "",
             f"{len(staged)} staged anomalies ({N_EACH} of each kind) and {len(on)} normal deliveries, all in random scenes with "
             "2–3 static boxes and the pushed box. Checks use only the tag code, the box colour and LiDAR occupancy "
             f"(`lastmeter/anomaly.py`). The first {N_PAIRED} normal scenes were run again with the checks off. Seed {SEED}, not used while tuning.", "",
             "| Staged anomaly | Detected as staged | Other alarms | Both photos stored | Mission finished and parked | Contacts |",
             "|---|---|---|---|---|---|"]
    for k in KINDS:
        rows = [r for r in staged if r["kind"] == k]
        lines.append(f"| {k.replace('_', ' ')} | {sum(k in r['found'] for r in rows)}/{len(rows)} | "
                     f"{sum(len([f for f in r['found'] if f != k]) for r in rows)} | {sum(r['photos'] == 2 for r in rows)}/{len(rows)} | "
                     f"{sum(r['parked'] for r in rows)}/{len(rows)} | {sum(r['contacts'] for r in rows)} |")
    lines += ["", "| Normal deliveries | Checks on | Checks off |", "|---|---|---|",
              f"| False alarms | {false_alarms} in {len(on)} runs | – |",
              f"| Full score (100) | {sum(r['total'] == 100 for r in on)}/{len(on)} | {sum(r['total'] == 100 for r in off)}/{len(off)} |",
              f"| Mission time (s), mean, same {len(off)} scenes | {np.mean([r['time_s'] for r in on[:len(off)]]):.1f} | {np.mean([r['time_s'] for r in off]):.1f} |",
              f"| Contacts (total) | {sum(r['contacts'] for r in on)} | {sum(r['contacts'] for r in off)} |",
              f"| Mean score | {np.mean([r['total'] for r in on]):.1f} | {np.mean([r['total'] for r in off]):.1f} |",
              "", f"Paired time difference (on − off): mean {dt.mean():+.2f} s, range {dt.min():+.2f} to {dt.max():+.2f} s.", "",
              "## Limits", "",
              "Even lighting, exact box colours and an exact map make these checks easier than on the real robot. The colour "
              "check needs an order list that says which colour belongs to which code; if the organiser's codes and colours are "
              "drawn independently, only the other two checks apply. An object lower than the LiDAR plane is not seen."]
    (OUT / "data" / "anomaly_summary.json").write_text(json.dumps({"normal": normal, "staged": staged}, indent=1))
    (OUT / "anomaly_table.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main("--skip-runs" in sys.argv)
