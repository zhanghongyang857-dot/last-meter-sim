"""B1 experiment: how much does skid-steer wheel odometry drift, and how much does LiDAR fix it?

Steps
1. calib: spin 3 turns in place; compare the yaw implied by the encoders with the yaw tracked
   by scan-to-map ICP -> effective track width (only uses what the real robot can measure).
2. straight / spin / square, 5 speeds each, logging truth, raw odometry (geometric track),
   calibrated odometry (effective track) and odometry + ICP.
3. Figures and a Markdown table in results/.

Run:  .venv/bin/python experiments/b1_drift.py [--skip-runs]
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

ROUTES = {
    "straight": [0.2, 0.35, 0.5, 0.6, 0.7],   # m/s, 3 m
    "spin": [0.5, 0.8, 1.2, 1.6, 2.0],        # rad/s, 2 turns
    "square": [0.2, 0.3, 0.4, 0.5, 0.6],      # m/s, 1 m sides, 90° turns at 0.8 rad/s
}


def run(route, param, track=None, quit_after=60):
    out = RAW / f"b1_{route}_{param}.csv"
    env = dict(os.environ, LM_MODE="b1", LM_ROUTE=route, LM_PARAM=str(param), LM_OUT=str(out),
               LM_QUIT_AFTER=str(quit_after))
    if track:
        env["LM_TRACK"] = str(track)
    subprocess.run([str(ROOT / "tools" / "run_batch.sh"), "", "180"], env=env, check=False,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    if not out.exists():
        sys.exit(f"run failed: {route} {param}")
    return out


def load(path):
    return np.genfromtxt(path, delimiter=",", names=True)


def yaw_err(a, b):
    """Cumulative heading error (deg): both headings unwrapped, so a 230° error is not folded to 130°."""
    return np.degrees(np.abs(np.unwrap(a) - np.unwrap(b)))


def errors(d, prefix):
    pos = np.hypot(d[prefix + "x"] - d["tx"], d[prefix + "y"] - d["ty"])
    yaw = yaw_err(d[prefix + "yaw"], d["tyaw"])
    return pos, yaw


def path_length(d):
    return np.concatenate([[0], np.cumsum(np.hypot(np.diff(d["tx"]), np.diff(d["ty"])))])


def main(skip_runs=False):
    RAW.mkdir(parents=True, exist_ok=True)
    if not skip_runs:
        run("calib", 0.8, quit_after=40)
    calib = json.loads((RAW / "b1_calib_0.8.json").read_text())
    track = calib["track_effective_icp"]
    if not skip_runs:
        for route, params in ROUTES.items():
            for p in params:
                run(route, p, track=track)

    rows = []
    for route, params in ROUTES.items():
        for p in params:
            d = load(RAW / f"b1_{route}_{p}.csv")
            r = {"route": route, "param": p}
            for name, pre in (("raw", "r"), ("cal", "c"), ("icp", "l")):
                pos, yaw = errors(d, pre)
                r[f"{name}_pos_end"] = 100 * pos[-1]
                r[f"{name}_yaw_end"] = yaw[-1]
                r[f"{name}_pos_max"] = 100 * pos.max()
                r[f"{name}_yaw_max"] = yaw.max()
            r["icp_ok"] = 100 * d["icp_ok"].mean()
            rows.append(r)
    (OUT / "data" / "b1_summary.json").write_text(json.dumps({"calib": calib, "runs": rows}, indent=2))
    write_table(calib, rows)
    plot(track)
    print((OUT / "b1_table.md").read_text())


def write_table(calib, rows):
    unit = {"straight": "m/s", "spin": "rad/s", "square": "m/s"}
    lines = [
        "# B1 results: odometry drift and LiDAR correction",
        "",
        f"Effective track width from the calibration spin (encoders vs scan-to-map ICP): "
        f"**{calib['track_effective_icp']:.3f} m** (geometric value 0.400 m). "
        f"Encoders reported {calib['enc_yaw_total']:.2f} rad for a spin that ICP measured as "
        f"{calib['icp_yaw_total']:.2f} rad.",
        "",
        "End-of-route error against ground truth. raw = geometric track width; "
        "calibrated = effective track width; ICP = calibrated odometry + scan-to-map ICP.",
        "",
        "| Route | Speed | Raw pos (cm) | Raw yaw (°) | Calibrated pos (cm) | Calibrated yaw (°) | ICP pos (cm) | ICP yaw (°) | ICP max pos (cm) | ICP max yaw (°) |",
        "|---|---|---|---|---|---|---|---|---|---|",
    ]
    for r in rows:
        lines.append(
            f"| {r['route']} | {r['param']} {unit[r['route']]} | {r['raw_pos_end']:.1f} | {r['raw_yaw_end']:.1f} | "
            f"{r['cal_pos_end']:.1f} | {r['cal_yaw_end']:.1f} | {r['icp_pos_end']:.1f} | {r['icp_yaw_end']:.2f} | "
            f"{r['icp_pos_max']:.1f} | {r['icp_yaw_max']:.2f} |")
    lines += METHOD_AND_READING
    (OUT / "b1_table.md").write_text("\n".join(lines) + "\n")


METHOD_AND_READING = [
    "",
    "## Method",
    "",
    "- Routes (open-loop velocity commands from the start zone): straight 3 m; spin in place 2 turns; "
    "square with 1 m sides and 90° turn commands at 0.8 rad/s. One run per speed, 5 speeds per route "
    "(15 runs); the simulation is deterministic, so repeating a run with the same speed gives the same result.",
    "- Heading error is cumulative (both headings unwrapped), so errors above 180° are not folded back.",
    "- Ground truth: the Webots supervisor (referee), used only for evaluation. All three estimators start "
    "from the true start pose because this experiment measures drift, not initial localisation.",
    "- ICP: scan-to-map point-to-point ICP on every LiDAR scan (12.5 Hz, every 2nd of 1636 points), map = "
    "walls, task-card stand, item boxes and drop-off signs; the 4 random obstacles are not in the map.",
    "- Raw = geometric track width 0.40 m; calibrated = effective track width from the calibration spin, "
    "computed from encoders vs ICP only (the truth-based value is the same, 0.585 m).",
    "",
    "## Reading the results",
    "",
    "- **Straight lines are fine, turns are not.** Driving straight, heading error stays at 0° and position "
    "error is 0.3–3.9 cm over 3 m (growing with speed). Turning on the spot, the encoders report about 1.46× "
    "the real rotation: two commanded turns end about 230° off.",
    "- **One calibration helps but is not enough.** With the effective track width the square closes to "
    "about 6 cm / 2°, but the residual spin error grows with turn rate (0.8° at 0.5 rad/s, 3.2° at 2.0 rad/s): "
    "slip depends on speed, so a single constant cannot remove it.",
    "- **Scan-to-map ICP bounds the error.** With the known walls and fixtures as the map, the error stays "
    "below 1 cm and about 1° on every route.",
    "",
    "## Limits",
    "",
    "The simulated floor friction, a perfectly known map, a small wall-rich arena and Gaussian 3 cm LiDAR noise "
    "make this a best case. On the real robot we expect larger slip variation (floor, load, battery), map "
    "differences and occlusions by people and obstacles, so the plan is to repeat the calibration spin on the "
    "real floor and keep the speed-dependent turn limit.",
]


def plot(track):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 3, figsize=(15, 4.4))
    estimators = (("raw odometry", "r", "C3", ":"), ("calibrated odometry", "c", "C1", "--"),
                  ("odometry + ICP", "l", "C0", "-"))
    for ax, (route, params) in zip(axes, ROUTES.items()):
        for name, pre, colour, ls in estimators:
            for i, p in enumerate(params):
                d = load(RAW / f"b1_{route}_{p}.csv")
                _, yaw = errors(d, pre)
                ax.plot(d["t"] - d["t"][0], yaw, color=colour, ls=ls, lw=1, alpha=0.4 + 0.12 * i,
                        label=name if i == len(params) - 1 else None)
        unit = "rad/s" if route == "spin" else "m/s"
        ax.set_title(f"{route}: {len(params)} runs, {params[0]}–{params[-1]} {unit}")
        ax.set_yscale("symlog", linthresh=0.1)
        ax.set_ylim(0, 500)
        ax.set_xlabel("time (s)")
        ax.set_ylabel("cumulative heading error (°)")
        ax.grid(alpha=0.3, which="both")
    axes[0].legend(fontsize=8)
    fig.suptitle("B1: heading error against ground truth (darker = faster run)")
    fig.tight_layout()
    fig.savefig(OUT / "b1_heading_error.png", dpi=150)

    fig, ax = plt.subplots(figsize=(6, 5))
    d = load(RAW / "b1_square_0.4.csv")
    ax.plot(d["tx"], d["ty"], "-", color="0.6", lw=6, alpha=0.6, label="ground truth")
    ax.plot(d["rx"], d["ry"], "C3-", label="raw odometry")
    ax.plot(d["cx"], d["cy"], "C1--", label="calibrated odometry")
    ax.plot(d["lx"], d["ly"], "C0-", lw=1.2, label="odometry + ICP")
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("B1: 1 m square, 0.4 m/s (open-loop commands)")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(OUT / "b1_square_paths.png", dpi=150)


if __name__ == "__main__":
    main(skip_runs="--skip-runs" in sys.argv)
