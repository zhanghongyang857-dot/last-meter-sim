"""Generate AprilTag (36h11) textures used in the Webots world.

Tag ids:
  0-5   task cards: id = 2 * pickup_index + dropoff_index (pickup 0-2, drop-off 0-1)
  10-12 item codes on the boxes at pickup stations
"""
from pathlib import Path

import cv2
import numpy as np

OUT = Path(__file__).resolve().parents[1] / "worlds" / "textures"
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)


def make(tag_id: int, px: int = 512, border: int = 64) -> None:
    tag = cv2.aruco.generateImageMarker(DICT, tag_id, px - 2 * border)
    img = np.full((px, px), 255, np.uint8)
    img[border:px - border, border:px - border] = tag
    cv2.imwrite(str(OUT / f"tag36h11_{tag_id:02d}.png"), img)


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    for i in list(range(6)) + [10, 11, 12]:
        make(i)
    print("tags written to", OUT)
