"""One guided run: calibrate, then step through every condition. The terminal says what to do; SPACE records, S skips, Q quits.

Run:  ../.venv/bin/python guided.py            (continues where it stopped; --colour adds the coloured item tags)
"""
import argparse
import csv
import json
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from lastmeter import arena as A  # noqa: E402
from lastmeter.vision import box_colour, detect_tags  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--camera", type=int, default=0)
ap.add_argument("--frames", type=int, default=30)
ap.add_argument("--square", type=float, default=0.025, help="printed chessboard square (m)")
ap.add_argument("--tag-size", type=float, default=0.12, help="printed black square of tag 0 (m)")
ap.add_argument("--colour", action="store_true")
a = ap.parse_args()

CALIB, OUT, COL = HERE / "calib.json", HERE / "measurements.csv", HERE / "colours.csv"
LIGHTS = [("bright", "开灯（正常室内光）"), ("dim", "关掉主灯，只留台灯或窗光"), ("side", "用手机手电从侧面照标签（模拟舞台光）")]
plan = [(lt, zh, ang, d) for lt, zh in LIGHTS for ang in (0, 30) for d in (0.5, 0.9, 1.5)]

if not CALIB.exists():
    print("\n第一步：标定。拿棋盘格对着摄像头，换不同角度和远近，画面出现彩色连线时按空格，拍满 15 张以上按 Q。")
    subprocess.run([sys.executable, str(HERE / "calibrate.py"), "--square", str(a.square), "--camera", str(a.camera)],
                   cwd=HERE, check=True)
cal = json.loads(CALIB.read_text())
K, dist = np.array(cal["K"]), np.array(cal["dist"])
cap = cv2.VideoCapture(a.camera)
if not cap.isOpened():
    raise SystemExit("打不开摄像头：到 系统设置 > 隐私与安全性 > 摄像头，允许你用的终端")


def capture(want_id, size, head):
    """Live view until SPACE; then returns N frames with their detections. None = skipped."""
    while True:
        ok, frame = cap.read()
        if not ok:
            raise SystemExit("摄像头没有画面")
        t = next((t for t in detect_tags(frame, size, K, dist) if t["id"] == want_id), None)
        txt = head + (f"   sees {t['distance']:.2f} m" if t is not None else "   no tag")
        cv2.putText(frame, txt, (10, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        cv2.imshow("guided", frame)
        k = cv2.waitKey(1) & 0xFF
        if k == ord("q"):
            raise SystemExit("已停止，下次运行会接着没做完的继续")
        if k == ord("s"):
            return None
        if k == ord(" "):
            out = []
            for _ in range(a.frames):
                _, f = cap.read()
                out.append((f, detect_tags(f, size, K, dist)))
            return out


def done(path, keys):
    return {tuple(r[k] for k in keys) for r in csv.DictReader(path.open())} if path.exists() else set()


def append(path, header, rows):
    new = not path.exists()
    with path.open("a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(header)
        w.writerows(rows)


have = done(OUT, ("light", "angle_deg", "true_distance_m"))
for i, (light, zh, ang, d) in enumerate(plan, 1):
    if (light, str(ang), str(d)) in have:
        continue
    print(f"\n[{i}/{len(plan)}] 标签 0 放在离镜头 {d * 100:.0f} cm 处，{'正对镜头' if ang == 0 else f'向一侧转 {ang}°'}；{zh}。放稳后按空格（S 跳过，Q 退出）")
    shots = capture(0, a.tag_size, f"{light} {ang} deg {d} m")
    if shots is None:
        continue
    rows = []
    for n, (_, tags) in enumerate(shots):
        t = next((t for t in tags if t["id"] == 0), None)
        rows.append([time.strftime("%Y-%m-%d %H:%M:%S"), light, ang, d, n, int(bool(tags)), int(t is not None),
                     f"{t['distance']:.4f}" if t is not None else ""])
    append(OUT, ["time", "light", "angle_deg", "true_distance_m", "frame", "detected", "id_correct", "est_distance_m"], rows)
    est = [float(r[-1]) for r in rows if r[-1]]
    print(f"    识别 {len(est)}/{len(rows)}" + (f"，平均测距 {np.mean(est) * 100:.1f} cm" if est else ""))

if a.colour:
    have = done(COL, ("light", "code"))
    for light, zh in LIGHTS:
        for code, colour, _ in A.ITEMS:
            if (light, str(code)) in have:
                continue
            print(f"\n彩色标签 {code}（{colour}）放在 90 cm 处正对镜头；{zh}。按空格")
            shots = capture(code, 0.08, f"{light} item {code} 0.9 m")
            if shots is None:
                continue
            rows = []
            for n, (f, tags) in enumerate(shots):
                t = next((t for t in tags if t["id"] == code), None)
                rows.append([light, code, colour, n, int(t is not None), box_colour(f, t)[0] if t is not None else ""])
            append(COL, ["light", "code", "true_colour", "frame", "id_correct", "seen_colour"], rows)
            print(f"    编码 {sum(r[4] for r in rows)}/{len(rows)}，颜色对 {sum(r[5] == colour for r in rows)}/{len(rows)}")
cap.release()
cv2.destroyAllWindows()
if OUT.exists():
    subprocess.run([sys.executable, str(HERE / "report.py")], cwd=HERE, check=True)
    print("\n完成。结果在 report.md 和 accuracy.png")
