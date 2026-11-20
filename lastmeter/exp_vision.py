"""Controller side of the recognition test (task card and item at a pickup station).

The referee places the robot (LM_SCENE AGV), the card (LM_CARD) and the items (LM_ITEMS).
The robot looks for up to 30 frames and votes; truth (LM_EXPECT) is used only to score.

Environment: LM_TARGET card | item, LM_EXPECT JSON, LM_OUT JSON path, LM_SAVE_IMG optional png path.
"""
import json
import os

import cv2

from . import arena as A
from .vision import Voter, box_colour, camera_matrix, detect_tags

TAG_SIZE_CARD = 0.2 * 384 / 512   # printed tag plate 0.2 m, black square is 384/512 of it
TAG_SIZE_ITEM = 0.16 * 384 / 512


def run(robot, io):
    target = os.environ["LM_TARGET"]
    expect = json.loads(os.environ["LM_EXPECT"])
    out = os.environ["LM_OUT"]
    io.enable_camera(True)
    K = camera_matrix(io.camera.getWidth(), io.camera.getHeight(), io.camera.getFov())
    for _ in range(30):
        io.step()
    voter = Voter(window=7, need=4)
    frames, result = [], None
    for k in range(30):
        for _ in range(2):
            io.step()
        img = io.image_bgr()
        if k == 0 and os.environ.get("LM_SAVE_IMG"):
            cv2.imwrite(os.environ["LM_SAVE_IMG"], img)
        tags = detect_tags(img, TAG_SIZE_CARD if target == "card" else TAG_SIZE_ITEM, K)
        if target == "card":
            ids = [t["id"] for t in tags if t["id"] < 6]
            obs = None
            if ids:
                p, d = A.decode_task_card(ids[0])
                obs = (p, d)
            frames.append({"ids": [t["id"] for t in tags],
                           "distance": tags[0].get("distance") if tags else None})
        else:
            items = [t for t in tags if t["id"] >= 10]
            obs = None
            if items:
                colour, conf = box_colour(img, items[0])
                obs = (items[0]["id"], colour)
                frames.append({"id": items[0]["id"], "colour": colour, "conf": conf,
                               "distance": items[0].get("distance")})
            else:
                frames.append({"id": None})
        voted = voter.add(obs)
        if voted is not None:
            result = voted
            break
    exp = tuple(expect)
    res = {"target": target, "expect": expect, "result": list(result) if result else None,
           "correct": result is not None and tuple(result) == exp,
           "code_correct": result is not None and result[0] == exp[0],
           "frames_used": len(frames), "frames": frames}
    with open(out, "w") as f:
        json.dump(res, f, indent=2, default=str)
    print("VISION done", json.dumps({k: res[k] for k in ("target", "expect", "result", "correct", "frames_used")}))
