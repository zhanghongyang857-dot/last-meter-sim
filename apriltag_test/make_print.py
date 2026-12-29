"""print_me.pdf: A4 pages at actual size - chessboard (25 mm squares), tag 0 (120 mm) and three coloured item tags (80 mm)."""
import sys
from pathlib import Path

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Rectangle

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lastmeter import arena as A  # noqa: E402
from lastmeter.vision import DICT  # noqa: E402

W, H = 297, 210          # A4 landscape, mm


def page(note):
    fig = plt.figure(figsize=(W / 25.4, H / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, W)
    ax.set_ylim(0, H)
    ax.axis("off")
    ax.text(12, 6, note + "   Print at 100 % (no scaling). Check: this bar is 100 mm", fontsize=8, va="center")
    ax.plot([180, 280], [6, 6], color="k", lw=1.5)
    return fig, ax


def tag(ax, tag_id, side):
    m = cv2.aruco.generateImageMarker(DICT, tag_id, 8)          # 8 x 8 cells, drawn as vector squares
    c, x0, y0 = side / 8, (W - side) / 2, (H - side) / 2 + 3
    ax.add_patch(Rectangle((x0 - c, y0 - c), side + 2 * c, side + 2 * c, color="white", lw=0))
    for i in range(8):
        for j in range(8):
            if m[i, j] == 0:
                ax.add_patch(Rectangle((x0 + j * c, y0 + (7 - i) * c), c, c, facecolor="k", edgecolor="k", lw=0.1))


with PdfPages(Path(__file__).with_name("print_me.pdf")) as pdf:
    fig, ax = page("Chessboard, 9 x 6 inner corners, 25 mm squares.")
    for i in range(10):
        for j in range(7):
            if (i + j) % 2 == 0:
                ax.add_patch(Rectangle((23.5 + 25 * i, 20 + 25 * j), 25, 25, color="k", lw=0))
    pdf.savefig(fig)
    fig, ax = page("Tag 36h11 id 0, black square 120 mm.")
    tag(ax, 0, 120)
    pdf.savefig(fig)
    for code, colour, rgb in A.ITEMS:
        fig, ax = page(f"Item {code} ({colour}), black square 80 mm.")
        ax.add_patch(Rectangle((W / 2 - 80, H / 2 + 3 - 80), 160, 160, color=rgb, lw=0))
        tag(ax, code, 80)
        pdf.savefig(fig)
print("wrote print_me.pdf")
