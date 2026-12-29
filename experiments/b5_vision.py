"""Recognition test in simulation: task cards and items at pickup stations.

For each target the referee places the robot at the nominal stop pose or with an offset
(the errors navigation may leave), then the robot votes over camera frames.

Run:  .venv/bin/python experiments/b5_vision.py [--skip-runs]
"""
import json
import math
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from lastmeter import arena as A  # noqa: E402

RAW = ROOT / "results" / "raw"
OUT = ROOT / "results"
# (name, lateral offset m (+ = left), extra distance m, yaw offset deg (+ = turned left))
OFFSETS = [(f"side {int(lat * 100)} cm, yaw {yaw:+d}°", lat, 0.0, yaw)
           for lat in (0.0, 0.15, 0.30) for yaw in (-20, 0, 20)] + [("0.4 m further", 0.0, 0.4, 0)]
CARDS = [1, 4]
PERMS = [[0, 1, 2]]


def robot_pose(zone, lateral, back, yaw_deg):
    yaw = zone.yaw
    fx, fy = math.cos(yaw), math.sin(yaw)          # facing direction
    lx, ly = -fy, fx                                # left
    return [zone.x + lateral * lx - back * fx, zone.y + lateral * ly - back * fy, yaw + math.radians(yaw_deg)]


def run(tag, env_extra):
    out = RAW / f"vis_{tag}.json"
    env = dict(os.environ, LM_MODE="vision", LM_OUT=str(out), LM_QUIT_AFTER="12", **env_extra)
    subprocess.run([str(ROOT / "tools" / "run_batch.sh"), "", "120"], env=env,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return json.loads(out.read_text())


def scenarios():
    for card in CARDS:
        for oi, (oname, lat, back, yaw) in enumerate(OFFSETS):
            pose = robot_pose(A.CARD_VIEW, lat, back, yaw)
            yield (f"card{card}_o{oi}", "card", oname, {
                "LM_TARGET": "card", "LM_CARD": str(card), "LM_SCENE": json.dumps({"AGV": pose}),
                "LM_EXPECT": json.dumps(list(A.decode_task_card(card)))})
    for pi, perm in enumerate(PERMS):
        for st in range(3):
            for oi, (oname, lat, back, yaw) in enumerate(OFFSETS):
                pose = robot_pose(A.PICKUPS[st], lat, back, yaw)
                tag_id, colour, _ = A.ITEMS[perm[st]]
                yield (f"item_p{pi}_s{st}_o{oi}", "item", oname, {
                    "LM_TARGET": "item", "LM_ITEMS": json.dumps(perm), "LM_SCENE": json.dumps({"AGV": pose}),
                    "LM_EXPECT": json.dumps([tag_id, colour])})


def main(skip_runs=False):
    RAW.mkdir(parents=True, exist_ok=True)
    rows = []
    for tag, target, oname, env in scenarios():
        r = json.loads((RAW / f"vis_{tag}.json").read_text()) if skip_runs else run(tag, env)
        rows.append({"tag": tag, "target": target, "offset": oname, "correct": r["correct"],
                     "code_correct": r["code_correct"], "frames": r["frames_used"], "result": r["result"],
                     "expect": r["expect"]})
    (OUT / "data" / "b5_summary.json").write_text(json.dumps(rows, indent=2))
    lines = ["# Recognition results (simulation)", "",
             "Robot placed by the referee at the stop pose or with an offset; 7-frame vote, accept at 4 agreeing frames, "
             "give up after 30 frames. Per offset: 2 task cards and the item at each of the 3 stations. "
             "Lateral offset + = robot shifted to its left; yaw + = robot turned to its left (so +side with -yaw keeps "
             "the tag near the image centre, +side with +yaw pushes it out of view).", "",
             "| Target | Offset | Runs | Fully correct | Code correct | Mean frames to decide |",
             "|---|---|---|---|---|---|"]
    for target in ("card", "item"):
        for oname, *_ in OFFSETS:
            rs = [r for r in rows if r["target"] == target and r["offset"] == oname]
            n = len(rs)
            lines.append(f"| {target} | {oname} | {n} | {sum(r['correct'] for r in rs)}/{n} | "
                         f"{sum(r['code_correct'] for r in rs)}/{n} | {sum(r['frames'] for r in rs) / n:.1f} |")
    wrong = [r for r in rows if not r["correct"]]
    lines += ["", "Failures: " + (", ".join(f"{r['tag']} (got {r['result']}, expected {r['expect']})" for r in wrong)
                                  if wrong else "none."),
              "", "## Reading the results", "",
              "- Every target was read correctly whenever the whole tag (with its white border) was in the image: "
              "never a wrong code or colour, only \"no decision\" when the tag was cut off.",
              "- At the stop pose the camera is only ~0.45 m from the item tag (0.56 m from the card), so the tag fills a large "
              "part of the 60° image. A heading error of 20° is enough to push its border out of the frame "
              "(see b5_clipped_tag_yaw20.png); a lateral offset is tolerated when the heading points back at the tag.",
              "- From 0.4 m further back the tag is read in every case. Design consequence for the mission: read the card "
              "and the item on the approach, about 0.9 m away, and if no decision is reached, rotate on the spot towards "
              "the known station position and look again.",
              "", "## Limits", "",
              "Simulated lighting is uniform and the tags are rendered without blur, glare or print defects, so this "
              "only shows the pipeline works and how far off the stop pose may be. Real-camera accuracy is measured "
              "separately in apriltag_test/."]
    (OUT / "b5_table.md").write_text("\n".join(lines) + "\n")
    print((OUT / "b5_table.md").read_text())


if __name__ == "__main__":
    main(skip_runs="--skip-runs" in sys.argv)
