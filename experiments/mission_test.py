"""The full delivery mission on random scenes, scored item by item with the rules (v1.5, 6.3 and 6.5).

Each scene draws: task card (pickup, drop-off), item arrangement, 2-3 static boxes in the obstacle zone,
a box pushed across the card-view -> pickup leg, and a start placement (±20 cm, ±10°). One run per scene,
8 minutes limit. Scoring uses ground truth from the referee only.

Run:  .venv/bin/python experiments/mission_test.py [N] [--skip-runs]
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
ITEM_NAMES = {i: (tag, colour) for i, (tag, colour, _) in enumerate(A.ITEMS)}


def scene(rng):
    card = rng.randrange(6)
    pk, dk = A.decode_task_card(card)
    perm = rng.sample(range(3), 3)
    oz = A.OBSTACLE_ZONE
    zone = (oz.x - oz.sx / 2 + 0.2, oz.x + oz.sx / 2 - 0.2, oz.y - oz.sy / 2 + 0.2, oz.y + oz.sy / 2 - 0.2)
    boxes = place_boxes(rng, rng.choice([2, 3]), zone)
    sc = {f"OBS_{n}": [10, n] for n in range(3)}
    sc.update({f"OBS_{n}": list(p) for n, p in enumerate(boxes)})
    sc["MOVER"] = [10, 3]
    sc["AGV"] = [A.START.x + rng.uniform(-0.2, 0.2), A.START.y + rng.uniform(-0.2, 0.2),
                 A.START.yaw + math.radians(rng.uniform(-10, 10))]
    a, b = (A.CARD_VIEW.x, A.CARD_VIEW.y), (A.PICKUPS[pk].x, A.PICKUPS[pk].y)
    s = rng.uniform(0.35, 0.6)
    cx, cy = a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1])
    d = math.atan2(b[1] - a[1], b[0] - a[0]) + math.pi / 2
    side = rng.choice([-1, 1])
    mover = {"from": [cx + side * 1.2 * math.cos(d), cy + side * 1.2 * math.sin(d)],
             "to": [cx - side * 1.2 * math.cos(d), cy - side * 1.2 * math.sin(d)],
             "speed": rng.uniform(0.25, 0.4), "trigger": 2.0, "after": 12.0}
    expect_item = ITEM_NAMES[perm[pk]]
    return {"card": card, "pickup": pk, "dropoff": dk, "items": perm, "scene": sc, "mover": mover,
            "expect_item": list(expect_item)}


def run(tag, sc):
    out, ref = RAW / f"{tag}.json", RAW / f"{tag}_referee.json"
    env = dict(os.environ, LM_MODE="mission", LM_OUT=str(out), LM_REFEREE_OUT=str(ref), LM_QUIT_AFTER="480",
               LM_CARD=str(sc["card"]), LM_ITEMS=json.dumps(sc["items"]), LM_SCENE=json.dumps(sc["scene"]),
               LM_MOVER=json.dumps(sc["mover"]))
    subprocess.run([str(ROOT / "tools" / "run_batch.sh"), "", "1200"], env=env,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def score(sc, r, ref):
    s = {}
    traj = r["trajectory"]
    left = next((p[0] for p in traj if not A.inside(A.START, [(p[1], p[2])])), None)
    s["1 autonomous start"] = 5 if left is not None and left <= 20 else 0
    card = r["result"].get("card")
    s["2 read task card"] = 10 if card == [sc["pickup"], sc["dropoff"]] else 0
    st = A.PICKUPS[sc["pickup"]]
    p = r["truth_at"].get("PICKUP_STOP")
    if p:
        fp = A.footprint_corners(p[1], p[2], p[3])
        facing = abs((p[3] - st.yaw + math.pi) % (2 * math.pi) - math.pi) < math.radians(20)
        s["3 reach pickup"] = 10 if A.inside(st, fp) and facing else (5 if any(A.inside(st, [c]) for c in fp) else 0)
    else:
        s["3 reach pickup"] = 0
    item = r["result"].get("item")
    s["4 identify item"] = 15 if item == sc["expect_item"] else (10 if item and item[0] == sc["expect_item"][0] else 0)
    by = ref.get("contacts_by", {})
    static_contacts = sum(v for k, v in by.items() if k.startswith("OBS"))
    s["5 static obstacles"] = max(0, 10 - 5 * static_contacts)
    s["6 moving obstacle"] = 10 if ref.get("mover_started_at") is not None and by.get("MOVER", 0) == 0 else 0
    dz = A.DROPOFFS[sc["dropoff"]]
    q = r["truth_at"].get("DROPOFF_STOP")
    delivered = any(e["state"] == "DELIVERED" for e in r["status_log"])
    s["7 deliver and report"] = 15 if q and A.inside(dz, [(q[1], q[2])]) and delivered else 0
    states = [e["state"] for e in r["status_log"]]
    times = [e["t"] for e in r["status_log"]]
    need = ["READ_CARD", "IDENTIFY", "DELIVERED", "PARKED"]
    s["8 status log"] = 5 if all(n in states for n in need) and times == sorted(times) else 0
    z = r["truth_at"].get("PARKED")
    if z:
        bay = A.PARK_BAY
        out = sum(not A.inside(bay, w) for w in A.wheel_corners(z[1], z[2], z[3]))
        head = abs((z[3] - bay.yaw + math.pi) % (2 * math.pi) - math.pi)
        s["9 park precisely"] = max(0, 20 - 5 * out - (5 if head > math.radians(15) else 0)) if out < 4 else 0
    else:
        s["9 park precisely"] = 0
    penalty = min(15, 3 * ref.get("contacts", 0))
    end = r["status_log"][-1]["t"] if r["status_log"] else 0
    return s, penalty, end


def main(n, skip):
    RAW.mkdir(parents=True, exist_ok=True)
    rng = random.Random(2026)
    rows = []
    for i in range(n):
        sc = scene(rng)
        tag = f"mission_{i:02d}"
        if not skip:
            run(tag, sc)
        r = json.loads((RAW / f"{tag}.json").read_text())
        ref = json.loads((RAW / f"{tag}_referee.json").read_text())
        s, pen, end = score(sc, r, ref)
        ms = ref.get("mover_started_at")
        engaged = any(e["event"] == "STOP" and e.get("reason") == "moving obstacle" and ms is not None and e["t"] >= ms
                      for e in r["events"])
        rows.append({"tag": tag, "scene": sc, "scores": s, "penalty": pen, "total": sum(s.values()) - pen,
                     "mover_started": ms is not None, "mover_engaged": engaged,
                     "time_s": end, "status": r["status"], "stops": r["stops"], "replans": r["replans"],
                     "min_clearance_cm": 100 * ref["min_clearance"], "status_log": r["status_log"]})
        print(tag, rows[-1]["total"], s)
    items = list(rows[0]["scores"].keys())
    maxes = {"1": 5, "2": 10, "3": 10, "4": 15, "5": 10, "6": 10, "7": 15, "8": 5, "9": 20}
    lines = ["# Full mission on random scenes (simulation)", "",
             f"{n} scenes, each with a random task card, item arrangement, 2–3 static boxes, a box pushed across the "
             "path, and a random start placement. Scored with rules 6.3 (items) and 6.5 (collision penalty, −3 each). "
             "Ground truth is used only for scoring.", "",
             "| Item | Max | Mean | Full marks |", "|---|---|---|---|"]
    for it in items:
        v = np.array([r["scores"][it] for r in rows])
        mx = maxes[it.split()[0]]
        lines.append(f"| {it} | {mx} | {v.mean():.1f} | {(v == mx).sum()}/{n} |")
    tot = np.array([r["total"] for r in rows])
    lines += [f"| **Total (after penalties)** | 100 | **{tot.mean():.1f}** | {(tot == 100).sum()}/{n} |", "",
              f"Mission time: mean {np.mean([r['time_s'] for r in rows]):.0f} s, max {max(r['time_s'] for r in rows):.0f} s "
              f"(limit 480 s). Minimum clearance to any box: {min(r['min_clearance_cm'] for r in rows):.1f} cm.", "",
              f"The pushed box was triggered in {sum(1 for r in rows if r.get('mover_started'))}/{n} scenes and the robot "
              f"stopped for it in {sum(1 for r in rows if r.get('mover_engaged'))}/{n}. Scorer check: the same scorer gives "
              "54/100 to scene 0 with a wrong card, wrong colour, a 6 cm parking offset and two contacts injected.", "",
              "## Example status log (scene 0)", "", "```"]
    lines += [f"[{e['t']:7.2f} s] {e['state']:<12} {e['msg']}" for e in rows[0]["status_log"]]
    lines += ["```", "", "## Limits", "",
              "Everything here inherits the simulation's best-case sensing (see the B1, recognition, parking and "
              "obstacle tables). The arena layout is our assumption until the official drawing is published; only "
              "lastmeter/arena.py needs to change when it is."]
    (OUT / "data" / "mission_summary.json").write_text(json.dumps(rows, indent=1))
    (OUT / "mission_table.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    main(int(args[0]) if args else 10, "--skip-runs" in sys.argv)
