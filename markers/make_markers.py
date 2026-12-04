"""Make the printable ArUco sheets, the calibration board and the figures for aruco_design.md.

Run from the repo root:  .venv/bin/python markers/make_markers.py
Extra IDs only (longer course):  .venv/bin/python markers/make_markers.py --ids 40-109
Outputs land next to this file (markers/).

Print the PDFs at **100 % / "Actual size"** (never "Fit to page"), then measure the 50 mm check bar
and one marker's black square with a ruler. Both must be exact, or the clearance will be wrong by the same %.
"""
from pathlib import Path

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Rectangle, Polygon
import numpy as np

OUT = Path(__file__).resolve().parent
A4_W, A4_H = 210.0, 297.0  # mm

# ---- terrain markers ------------------------------------------------------------------------------
DICT_ID = cv2.aruco.DICT_4X4_50     # 4x4 bits: big cells, easiest to read close up and at low resolution
MARKER_MM = 80.0                    # black square edge (this is the size you give solvePnP)
QUIET_MM = 9.0                      # white border around it (must stay white after gluing)
N_MARKERS = 40                      # IDs 0..39: 30 for a 3 m course at 10 cm pitch + 10 spares
DICT = cv2.aruco.getPredefinedDictionary(DICT_ID)

# ---- calibration board (different dictionary, so it is never confused with terrain markers) ------
CH_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
CH_SQ, CH_COLS, CH_ROWS = 25.0, 7, 10     # 7 x 10 squares of 25 mm = 175 x 250 mm (fits A4)
CH_MARK = 18.0


def bits(dictionary, idx, cells):
    """Marker as a cells x cells array, 1 = black (includes the 1-cell black border)."""
    img = cv2.aruco.generateImageMarker(dictionary, idx, cells, borderBits=1)
    return (img < 128).astype(int)


def draw_cells(ax, b, x0, y0, size):
    """Vector-draw a bit matrix with its top-left corner at (x0, y0) mm, y measured downward."""
    n = b.shape[0]
    c = size / n
    for r in range(n):
        for k in range(n):
            if b[r, k]:
                # matplotlib y is upward, so flip
                ax.add_patch(Rectangle((x0 + k * c, A4_H - (y0 + (r + 1) * c)), c, c,
                                       facecolor="black", edgecolor="black", linewidth=0.05))


def a4_axes(fig):
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, A4_W)
    ax.set_ylim(0, A4_H)
    ax.set_aspect("equal")
    ax.axis("off")
    return ax


def check_bar(ax, y_mm):
    ax.add_patch(Rectangle((20, A4_H - y_mm - 3), 50, 3, facecolor="black"))
    ax.text(72, A4_H - y_mm - 2.2, "<- this bar must measure exactly 50 mm (print at 100 %, not 'fit to page')",
            fontsize=6.5, va="center")


def marker_pages(first=0, last=N_MARKERS - 1, dict_id=DICT_ID, dict_name="DICT_4X4_50", path=None):
    """IDs first..last (inclusive), 4 per A4 page. The 4x4 dictionaries are nested (the first 50 of
    DICT_4X4_250 are exactly DICT_4X4_50), so sheets from different ranges mix on one course."""
    dictionary = cv2.aruco.getPredefinedDictionary(dict_id)
    ids = list(range(first, last + 1))
    n_pages = (len(ids) + 3) // 4
    tile = MARKER_MM + 2 * QUIET_MM           # 98 mm
    gap = 6.0
    x_start = (A4_W - (2 * tile + gap)) / 2
    y_start = 30.0
    path = path or OUT / "aruco_4x4_50_80mm_ids00-39_A4.pdf"
    with PdfPages(path) as pdf:
        for page in range(n_pages):
            fig = plt.figure(figsize=(A4_W / 25.4, A4_H / 25.4))
            ax = a4_axes(fig)
            ax.text(A4_W / 2, A4_H - 12, f"Pushpak Vimaan terrain markers  |  ArUco {dict_name}  |  "
                    f"black square = {MARKER_MM:.0f} mm  |  page {page + 1}/{n_pages}",
                    ha="center", fontsize=8)
            check_bar(ax, 18)
            for j, idx in enumerate(ids[page * 4:page * 4 + 4]):
                col, row = j % 2, j // 2
                tx = x_start + col * (tile + gap)
                ty = y_start + row * (tile + 20)
                # dashed cut line = outer edge of the white quiet zone
                ax.add_patch(Rectangle((tx, A4_H - ty - tile), tile, tile, fill=False,
                                       linestyle=(0, (2, 2)), linewidth=0.4, edgecolor="0.55"))
                draw_cells(ax, bits(dictionary, idx, 6), tx + QUIET_MM, ty + QUIET_MM, MARKER_MM)
                # ID label OUTSIDE the cut line (write the ID on the back before cutting)
                ax.text(tx + tile / 2, A4_H - ty - tile - 5, f"ID {idx}   (arrow = front edge, point it along +X of the course)",
                        ha="center", fontsize=7)
                ax.annotate("", xy=(tx + tile / 2, A4_H - ty + 4.5), xytext=(tx + tile / 2, A4_H - ty + 0.5),
                            arrowprops=dict(arrowstyle="-|>", lw=0.6, color="0.3"))
            pdf.savefig(fig)
            if page == 0 and first == 0:
                fig.savefig(OUT / "print_sheet_page1_preview.png", dpi=110)
            plt.close(fig)
    return path


def charuco_page():
    board = cv2.aruco.CharucoBoard((CH_COLS, CH_ROWS), CH_SQ / 1000, CH_MARK / 1000, CH_DICT)
    px_per_mm = 12
    img = board.generateImage((int(CH_COLS * CH_SQ * px_per_mm), int(CH_ROWS * CH_SQ * px_per_mm)), marginSize=0)
    path = OUT / "charuco_calibration_7x10_25mm_A4.pdf"
    fig = plt.figure(figsize=(A4_W / 25.4, A4_H / 25.4))
    ax = a4_axes(fig)
    w, h = CH_COLS * CH_SQ, CH_ROWS * CH_SQ
    x0, y0 = (A4_W - w) / 2, 28
    ax.imshow(img, cmap="gray", extent=(x0, x0 + w, A4_H - y0 - h, A4_H - y0), interpolation="nearest")
    ax.text(A4_W / 2, A4_H - 12, f"ChArUco calibration board  |  DICT_5X5_100  |  {CH_COLS}x{CH_ROWS} squares, "
            f"square {CH_SQ:.0f} mm, marker {CH_MARK:.0f} mm", ha="center", fontsize=8)
    check_bar(ax, 18)
    ax.text(A4_W / 2, 12, "Glue flat on stiff board. Measure one square after printing and use the measured value.",
            ha="center", fontsize=7)
    fig.savefig(path)
    fig.savefig(OUT / "charuco_preview.png", dpi=80)
    plt.close(fig)
    return path


def single_marker_figure():
    fig, axs = plt.subplots(1, 4, figsize=(11, 3.4))
    for ax, idx in zip(axs, [0, 1, 2, 3]):
        b = bits(DICT, idx, 6)
        canvas = np.ones((8, 8))
        canvas[1:7, 1:7] = 1 - b
        ax.imshow(canvas, cmap="gray", vmin=0, vmax=1, interpolation="nearest")
        ax.set_title(f"DICT_4X4_50  ID {idx}", fontsize=10)
        ax.set_xticks([]); ax.set_yticks([])
        for s in ax.spines.values():
            s.set_color("0.7")
    fig.suptitle(f"Terrain markers: black square {MARKER_MM:.0f} mm = 1-cell black border + 4x4 data cells "
                 f"({MARKER_MM / 6:.1f} mm each); white border >= {QUIET_MM:.0f} mm all round", fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.92))
    fig.savefig(OUT / "aruco_marker_examples.png", dpi=130)
    plt.close(fig)


def layout_figure():
    """Side and top view of an example 3 m course with markers every 10 cm."""
    # (x_start, x_end, height) of box tops; ramps as (x0, x1, h0, h1)
    flat = [(0.0, 0.5, 0.0), (0.5, 1.0, 0.10), (1.0, 1.3, 0.0), (1.3, 1.8, 0.15),
            (2.4, 3.0, 0.0)]
    ramp = (1.8, 2.4, 0.15, 0.0)

    def surf(x):
        for a, b, h in flat:
            if a <= x < b:
                return h
        a, b, h0, h1 = ramp
        if a <= x < b:
            return h0 + (h1 - h0) * (x - a) / (b - a)
        return 0.0

    fig, (a1, a2) = plt.subplots(2, 1, figsize=(12, 6.4), gridspec_kw=dict(height_ratios=[1.25, 1]))
    xs = np.linspace(0, 3.0, 601)
    hs = np.array([surf(x) for x in xs])
    a1.fill_between(xs, -0.02, hs, color="#c8a26b", label="cardboard / floor")
    a1.plot(xs, hs + 0.20, "--", color="#2a7ab9", lw=1.2, label="20 cm clearance path")
    a1.plot(xs, hs + 0.10, "-", color="#d1495b", lw=1.6, label="10 cm clearance path")
    mx = np.arange(0.05, 3.0, 0.10)
    for i, x in enumerate(mx):
        h = surf(x)
        a1.plot([x - 0.04, x + 0.04], [h, h], color="black", lw=3.5, solid_capstyle="butt")
        a1.text(x, h - 0.018, str(i), fontsize=6, ha="center", va="top", color="white" if h > 0.02 else "black")
    # drone + camera view at one position
    dx, dh = 0.82, surf(0.82) + 0.10
    a1.add_patch(Rectangle((dx - 0.12, dh), 0.24, 0.12, color="0.25", alpha=0.85))
    cam = np.array([dx + 0.10, dh + 0.12])
    t1, t2 = np.radians(60 - 25.6), np.radians(60 + 25.6)
    for t in (t1, t2):
        L = (cam[1] - 0.10) / np.sin(t)
        a1.plot([cam[0], cam[0] + L * np.cos(t)], [cam[1], cam[1] - L * np.sin(t)], color="#e0a400", lw=1)
    a1.text(cam[0] + 0.02, cam[1] + 0.015, "camera 60° down\nsees ~2-32 cm ahead", fontsize=7.5)
    a1.set_xlim(-0.02, 3.02); a1.set_ylim(-0.03, 0.52)
    a1.set_ylabel("height (m)"); a1.set_title("Side view: example 3 m course, 8 cm markers every 10 cm (numbers = marker ID)")
    a1.legend(loc="upper right", fontsize=8, ncol=3)
    a1.set_aspect("equal")

    # top view
    a2.add_patch(Rectangle((0, -0.25), 3.0, 0.5, color="#efe2cc"))
    for a, b, h in flat:
        if h > 0:
            a2.add_patch(Rectangle((a, -0.25), b - a, 0.5, color="#c8a26b"))
    a2.add_patch(Rectangle((ramp[0], -0.25), ramp[1] - ramp[0], 0.5, color="#d9bb8c"))
    for i, x in enumerate(mx):
        a2.add_patch(Rectangle((x - 0.04, -0.04), 0.08, 0.08, color="black"))
        a2.text(x, 0.06, str(i), fontsize=6, ha="center")
    a2.annotate("", xy=(2.95, -0.18), xytext=(0.05, -0.18), arrowprops=dict(arrowstyle="-|>", color="#d1495b"))
    a2.text(1.5, -0.215, "flight direction (+X). Markers stay on the centre line; ±10 cm sideways drift still keeps 2 in view",
            ha="center", fontsize=8, color="#d1495b")
    a2.set_xlim(-0.02, 3.02); a2.set_ylim(-0.26, 0.26); a2.set_aspect("equal")
    a2.set_xlabel("distance along course (m)"); a2.set_title("Top view (course 50 cm wide here; width is your choice)")
    fig.tight_layout()
    fig.savefig(OUT / "terrain_layout_example.png", dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    import sys
    if len(sys.argv) == 3 and sys.argv[1] == "--ids":       # e.g. --ids 40-109: only that marker range
        a, b = (int(v) for v in sys.argv[2].split("-"))
        print(marker_pages(a, b, cv2.aruco.DICT_4X4_250, "DICT_4X4_250",
                           OUT / f"aruco_4x4_250_80mm_ids{a:02d}-{b}_A4.pdf"))
        sys.exit()
    print(marker_pages())
    print(charuco_page())
    single_marker_figure()
    layout_figure()
    print("figures written to", OUT)
