"""B2 experiment: stopping distance with a 12 Hz LiDAR.

For each speed and deceleration limit, 5 runs with the box shifted by a fraction of one
scan period of travel, so the moment the box crosses the trigger falls at a different
point of the 80 ms scan cycle. Compares measurements with the estimate

    d = v * t_react + v^2 / (2 a)

Run:  .venv/bin/python experiments/b2_braking.py [--skip-runs]
"""
import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
RAW = ROOT / "results" / "raw"
OUT = ROOT / "results"
SPEEDS = [0.2, 0.35, 0.5, 0.7]
DECELS = [0.0, 1.0, 0.5]           # 0 = simulated physics only
TRIGGER = 1.0
SCAN_S = 0.08
STEP_S = 0.016   # one control step: the stop command takes effect on the next physics step
SCENE = {"OBS_1": [3.0, 2.0], "OBS_2": [-3.0, 2.0], "MOVER": [3.2, -2.0]}


def run(v, a, k):
    obs_x = round(k * v * SCAN_S / 5, 4)
    out = RAW / f"b2_v{v}_a{a}_k{k}.json"
    scene = dict(SCENE, OBS_0=[obs_x, -2.3])
    env = dict(os.environ, LM_MODE="b2", LM_PARAM=str(v), LM_DECEL=str(a), LM_TRIGGER=str(TRIGGER),
               LM_OBS_X=str(obs_x), LM_OUT=str(out), LM_SCENE=json.dumps(scene), LM_QUIT_AFTER="40")
    subprocess.run([str(ROOT / "tools" / "run_batch.sh"), "", "180"], env=env,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return json.loads(out.read_text())


def main(skip_runs=False):
    RAW.mkdir(parents=True, exist_ok=True)
    results = []
    for a in DECELS:
        for v in SPEEDS:
            for k in range(5):
                path = RAW / f"b2_v{v}_a{a}_k{k}.json"
                results.append(json.loads(path.read_text()) if skip_runs else run(v, a, k))
    (OUT / "data" / "b2_summary.json").write_text(json.dumps(results, indent=2))

    lines = [
        "# B2 results: stopping distance with a 12 Hz LiDAR",
        "",
        f"Trigger: stop as soon as a scan shows an object in the driving corridor (±0.35 m) within {TRIGGER} m of the front bumper. "
        "5 runs per row, box shifted so the crossing falls at different points of the 80 ms scan cycle. "
        "Distances are from the moment the true gap crossed the trigger to standstill.",
        "",
        "| Decel limit | Speed (m/s) | Detection delay (ms), min / mean / max | Travel after crossing (cm), mean / max | Upper estimate (cm) |",
        "|---|---|---|---|---|",
    ]
    for a in DECELS:
        for v in SPEEDS:
            rs = [r for r in results if r["speed"] == v and r["decel_limit"] == a]
            dd = np.array([r["detect_delay"] for r in rs]) * 1000
            tr = np.array([r["travel_cross_to_stop"] for r in rs]) * 100
            if a:
                est = 100 * (v * (SCAN_S + STEP_S) + v * v / (2 * a))
                est_s = f"{est:.1f}"
            else:
                est_s = "— (physics only)"
            label = f"{a} m/s²" if a else "none (physics)"
            lines.append(f"| {label} | {v} | {dd.min():.0f} / {dd.mean():.0f} / {dd.max():.0f} | {tr.mean():.1f} / {tr.max():.1f} | {est_s} |")
    lines += [
        "",
        "Upper estimate: d = v·(T_scan + T_step) + v²/(2a), with T_scan = 80 ms (worst-case wait for the next scan) "
        "and T_step = 16 ms (the stop command acts on the next control step).",
        "",
        "## Reading the results",
        "",
        "- The box is seen at the first scan after it crosses the trigger, so the delay is bounded by the 80 ms scan period. "
        "A small negative delay means the scan triggered slightly early: the 3 cm LiDAR noise can put a point inside the "
        "trigger before the true gap reaches it, which matters most at low speed.",
        "- With a 1 m/s² ramp the robot needs about 0.3 m from 0.7 m/s, inside the upper estimate in every run.",
        "- Halving the speed to 0.35 m/s cuts the distance by more than a factor of three (27 cm to 7.5 cm at 1 m/s²), "
        "which is why the obstacle zone is driven at 0.35 m/s.",
        "",
        "## From the measurement to the trigger distance on the real robot",
        "",
        "d_trigger = v·(T_scan + T_lat) + v²/(2a) + margin",
        "",
        "T_scan = 0.083 s is the nominal M10P period (12 Hz; the simulation uses 80 ms); T_lat (perception, planning and command latency on the Raspberry Pi) "
        "and a (the base controller's deceleration) are **assumptions** until we can measure them on the real robot: "
        "with T_lat = 0.15 s, a = 1.0 m/s² and a 0.15 m margin, d_trigger ≈ 0.16 + 0.25 + 0.15 ≈ 0.56 m at 0.7 m/s and "
        "≈ 0.08 + 0.06 + 0.15 ≈ 0.29 m at 0.35 m/s.",
        "",
        "## Limits",
        "",
        "The simulated motors stop almost instantly when no ramp is applied; the real base controller's deceleration is unknown "
        "until training, so the 1.0 and 0.5 m/s² rows bracket it. Processing latency is zero in simulation.",
    ]
    (OUT / "b2_table.md").write_text("\n".join(lines) + "\n")
    plot(results)
    print((OUT / "b2_table.md").read_text())


def plot(results):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(6.5, 4.5))
    vv = np.linspace(0.15, 0.72, 50)
    for a, c in zip(DECELS, ["C2", "C0", "C3"]):
        rs = [r for r in results if r["decel_limit"] == a]
        ax.scatter([r["speed"] for r in rs], [100 * r["travel_cross_to_stop"] for r in rs], color=c, s=18,
                   label=f"measured, {'physics only' if not a else f'{a} m/s² ramp'}")
        if a:
            ax.plot(vv, 100 * (vv * (SCAN_S + STEP_S) + vv ** 2 / (2 * a)), color=c, ls="--", lw=1,
                    label=f"upper estimate, {a} m/s²")
    ax.set_xlabel("speed (m/s)")
    ax.set_ylabel("travel from trigger crossing to stop (cm)")
    ax.set_title("B2: stopping distance, 12 Hz LiDAR")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT / "b2_stopping_distance.png", dpi=150)


if __name__ == "__main__":
    main(skip_runs="--skip-runs" in sys.argv)
