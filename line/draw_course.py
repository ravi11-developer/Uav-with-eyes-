"""Draw the cardboard line course: top, side and front views (line/course_views.png).

Numbers = line/markers_line.yaml + config/drone.yaml: 40 markers (ids 0-39), 76 mm black square, 93 mm tile (printed at 95 %),
one every 10 cm, id 0 at 10 cm from the start mark, strip 12 cm wide, camera 12 cm up / 10 cm ahead / 45 deg down.
Run: .venv/bin/python line/draw_course.py
"""
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon

OUT = Path(__file__).resolve().parent / "course_views.png"

# cm, course frame (x along the line, 0 = start mark)
START, END = -10.0, 410.0          # cardboard from 10 cm behind the start mark to 10 cm past marker 39's centre
W = 12.0                           # strip width
TILE, BLACK = 9.3, 7.6
IDS = range(40)
X = [10.0 * (i + 1) for i in IDS]  # marker centres
JOINS = [105.0, 205.0, 305.0]      # cardboard joins: in the ~7 mm gaps between tiles
T = 0.4                            # cardboard thickness (drawn exaggerated in the side/front views)
H_HOVER, CAM_UP, CAM_AHEAD, TILT = 15.0, 12.0, 10.0, 45.0
LAST_STOP = 340.0                  # longest --line from the start (line_run.md: ends >= 50 cm before the last marker)

CARD, PAPER, INK, DRONE, VIEW = "#c8a26b", "white", "black", "#3b6fb6", "#f2c14e"


def tile(ax, x, y0, label=True, arrow=True):
    ax.add_patch(Rectangle((x - TILE / 2, y0 - TILE / 2), TILE, TILE, fc=PAPER, ec="#999", lw=0.5))
    ax.add_patch(Rectangle((x - BLACK / 2, y0 - BLACK / 2), BLACK, BLACK, fc=INK, ec=INK))
    if arrow:   # printed arrow / top edge of the marker points along +x
        ax.annotate("", (x + 3.0, y0), (x - 3.0, y0), arrowprops=dict(arrowstyle="-|>", color="white", lw=1.2))


fig = plt.figure(figsize=(16, 13))
gs = fig.add_gridspec(4, 2, height_ratios=[1.0, 1.5, 1.6, 0.25], width_ratios=[2.2, 1], hspace=0.45, wspace=0.15)

# ---- 1. top view, whole course (width stretched x4 so it is visible) ---------------------------------------
ax = fig.add_subplot(gs[0, :])
S = 4.0
ax.add_patch(Rectangle((START, -W / 2 * S), END - START, W * S, fc=CARD, ec="#7a5a2b", lw=1))
for j in JOINS:
    ax.plot([j, j], [-W / 2 * S, W / 2 * S], color="#7a5a2b", lw=1.2, ls="--")
for i, x in zip(IDS, X):
    ax.add_patch(Rectangle((x - TILE / 2, -TILE / 2 * S), TILE, TILE * S, fc=PAPER, ec="#999", lw=0.3))
    ax.add_patch(Rectangle((x - BLACK / 2, -BLACK / 2 * S), BLACK, BLACK * S, fc=INK))
    if i % 5 == 0 or i == 39:
        ax.text(x, W / 2 * S + 3, str(i), ha="center", fontsize=8)
ax.plot(0, 0, "r+", ms=14, mew=2.5)
ax.text(-8, -W / 2 * S - 3, "START (x=0)", ha="left", va="top", color="r", fontsize=8, fontweight="bold")
ax.plot([0, LAST_STOP], [-W / 2 * S - 15, -W / 2 * S - 15], color="green", lw=4, alpha=0.6)
ax.text(LAST_STOP / 2, -W / 2 * S - 18, va="top", s=f"max flight: 0 -> {LAST_STOP:.0f} cm", ha="center", color="green",
        fontsize=9, fontweight="bold")
ax.annotate("", (END, -W / 2 * S - 30), (START, -W / 2 * S - 30), arrowprops=dict(arrowstyle="<->"))
ax.text((START + END) / 2, -W / 2 * S - 33, va="top", s= f"cardboard length {END - START:.0f} cm = {(END - START) / 100:.2f} m",
        ha="center", fontsize=11, fontweight="bold")
for j in JOINS:
    ax.text(j, -W / 2 * S - 3, f"join {j:.0f}", ha="center", va="top", fontsize=7, color="#7a5a2b")
ax.annotate("flight direction (+x, all arrows)", (60, W / 2 * S + 14), (-8, W / 2 * S + 14),
            arrowprops=dict(arrowstyle="-|>", color="r"), color="r", fontsize=9, va="center")
ax.set_xlim(START - 8, END + 8)
ax.set_ylim(-W / 2 * S - 42, W / 2 * S + 22)
ax.set_yticks([])
ax.set_xlabel("x along the line (cm)")
ax.set_title("1. TOP VIEW: whole course, 40 markers (ids 0-39), width drawn 4x so it is visible", loc="left",
             fontweight="bold")
for s in ("left", "right", "top"):
    ax.spines[s].set_visible(False)

# ---- 2. top view, first 60 cm to scale ------------------------------------------------------------------
ax = fig.add_subplot(gs[1, :])
ax.add_patch(Rectangle((START, -W / 2), 70, W, fc=CARD, ec="#7a5a2b"))
for i, x in list(zip(IDS, X))[:5]:
    tile(ax, x, 0)
    ax.text(x, 4.6, f"id {i}", ha="center", fontsize=9)
ax.plot(0, 0, "r+", ms=22, mew=3)
ax.text(0, -7.5, "start mark (drone centre)", ha="center", color="r", fontsize=9)
dim = dict(arrowprops=dict(arrowstyle="<->", lw=0.9), fontsize=8)
ax.annotate("", (10, 8), (0, 8), **dim); ax.text(5, 8.5, "10 cm", ha="center", fontsize=9)
ax.annotate("", (20, 8), (10, 8), **dim); ax.text(15, 8.5, "10 cm pitch", ha="center", fontsize=9)
ax.annotate("", (30, 8), (20, 8), **dim); ax.text(25, 8.5, "10 cm", ha="center", fontsize=9)
ax.annotate("", (-10, -W / 2), (-10, W / 2), **dim); ax.text(-11, 0, "12 cm\nstrip", ha="right", va="center", fontsize=9)
ax.annotate("", (34.65, -6.6), (25.35, -6.6), **dim); ax.text(30, -8.3, "tile 9.3 cm", ha="center", fontsize=9)
ax.annotate("", (43.8, -6.6), (36.2, -6.6), **dim); ax.text(40, -8.3, "black 7.6 cm", ha="center", fontsize=9)
ax.annotate("gap ~7 mm", (45, -5.2), (51, -8.3), ha="center", fontsize=9, arrowprops=dict(arrowstyle="->", lw=0.7))
ax.text(45, 6.8, "1.35 cm card each side of the tile", fontsize=8, color="#7a5a2b")
ax.set_xlim(-22, 62); ax.set_ylim(-10, 10); ax.set_aspect("equal")
ax.set_xlabel("x (cm)"); ax.set_ylabel("y (cm), + = left")
ax.set_title("2. TOP VIEW, first 60 cm, TO SCALE (white arrow = printed marker arrow, points along +x)",
             loc="left", fontweight="bold")

# ---- 3. side view -------------------------------------------------------------------------------------
ax = fig.add_subplot(gs[2, 0])
ax.add_patch(Rectangle((START, -T), 90, T, fc=CARD, ec="#7a5a2b"))
for x in X[:8]:
    ax.add_patch(Rectangle((x - TILE / 2, 0), TILE, 0.15, fc=INK))
ax.axhline(-T, color="gray", lw=0.8); ax.text(75, -1.6, "floor", color="gray")
# drone (schematic) at hover height, gear bottom at z = 15
g = H_HOVER
ax.plot([-6, -6], [g, g + 4], color=DRONE, lw=2); ax.plot([6, 6], [g, g + 4], color=DRONE, lw=2)
ax.add_patch(Rectangle((-12, g + 4), 24, 3, fc=DRONE, alpha=0.85))
for px in (-12, 12):
    ax.plot([px - 6, px + 6], [g + 8, g + 8], color=DRONE, lw=3)
cx, cz = CAM_AHEAD, g + CAM_UP
ax.plot(cx, cz, "ko", ms=7)
# camera looks 45 deg down; along the course the portrait image spans 110 deg
for a in (TILT - 55, TILT + 55):
    r = math.radians(a)
    d = cz / math.tan(r) if a > 0 else 90
    ax.plot([cx, cx + d], [cz, cz - d * math.tan(r)], color="orange", lw=1, ls="--")
r0 = math.radians(TILT)
ax.annotate("", (cx + cz / math.tan(r0), 0), (cx, cz), arrowprops=dict(arrowstyle="-|>", color="orange", lw=1.5))
ax.text(cx + 1.5, cz + 1.0, "camera 45 deg down\n(12 cm above gear, 10 cm ahead)", fontsize=8)
ax.annotate("", (-16, g), (-16, 0), **dim); ax.text(-17, g / 2, "hover 15 cm\n(gear clearance)", ha="right",
                                                         va="center", fontsize=9)
ax.plot(0, 0, "r^", ms=9); ax.text(0, -3, "start", ha="center", color="r", fontsize=8)
ax.text(40, -3.4, f"cardboard ~3-5 mm thick (drawn {T * 10:.0f} mm), markers glued flat on top", fontsize=8,
        ha="center")
ax.set_xlim(-32, 80); ax.set_ylim(-5, 38); ax.set_aspect("equal")
ax.set_xlabel("x (cm)"); ax.set_ylabel("z (cm)")
ax.set_title("3. SIDE VIEW (from the left), to scale, drone schematic", loc="left", fontweight="bold")

# ---- 4. front view ---------------------------------------------------------------------------------------
ax = fig.add_subplot(gs[2, 1])
ax.add_patch(Rectangle((-W / 2, -T), W, T, fc=CARD, ec="#7a5a2b"))
ax.add_patch(Rectangle((-TILE / 2, 0), TILE, 0.15, fc=PAPER, ec="#999"))
ax.add_patch(Rectangle((-BLACK / 2, 0), BLACK, 0.15, fc=INK))
ax.axhline(-T, color="gray", lw=0.8)
ax.plot([-6, -6], [g, g + 4], color=DRONE, lw=2); ax.plot([6, 6], [g, g + 4], color=DRONE, lw=2)
ax.add_patch(Rectangle((-10, g + 4), 20, 3, fc=DRONE, alpha=0.85))
ax.plot([-22, -2], [g + 8, g + 8], color=DRONE, lw=3); ax.plot([2, 22], [g + 8, g + 8], color=DRONE, lw=3)
ax.plot(0, g + CAM_UP, "ko", ms=7)
ax.annotate("", (W / 2, -2.2), (-W / 2, -2.2), **dim); ax.text(0, -4, "12 cm strip", ha="center", fontsize=9)
ax.annotate("", (TILE / 2, 2.2), (-TILE / 2, 2.2), **dim); ax.text(0, 3, "tile 9.3", ha="center", fontsize=8)
ax.annotate("", (16, g), (16, 0), **dim); ax.text(16.5, g / 2, "15 cm", fontsize=9)
ax.text(0, g + 12.3, "camera", ha="center", fontsize=8, va="bottom")
ax.set_xlim(-25, 25); ax.set_ylim(-6, 38); ax.set_aspect("equal")
ax.set_xlabel("y (cm)")
ax.set_title("4. FRONT VIEW (looking along +x)", loc="left", fontweight="bold")

# ---- notes ------------------------------------------------------------------------------------------------
ax = fig.add_subplot(gs[3, :]); ax.axis("off")
ax.text(0, 0.5,
        "Cardboard: 420 cm x 12 cm, cut into 4 pieces: 115 + 100 + 100 + 105 cm (joins at x = 105, 205, 305 cm fall "
        "in the gaps between tiles, never under a marker). Tape every edge and every join to the floor.\n"
        "Markers: DICT_4X4_50, ids 0-39 in order, centre of id n at x = 10(n+1) cm, y = 0. Arrows all point along "
        "+x. After gluing, tape-measure each centre and correct line/markers_line.yaml.",
        fontsize=9.5, va="center")

fig.suptitle("Line course (cardboard terrain): top, side and front views", fontsize=15, fontweight="bold")
fig.savefig(OUT, dpi=130, bbox_inches="tight")
print(OUT)
