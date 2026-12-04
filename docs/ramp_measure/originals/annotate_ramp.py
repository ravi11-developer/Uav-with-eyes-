import sys
import cv2
import numpy as np

SRC, OUT = sys.argv[1], sys.argv[2]
F = cv2.FONT_HERSHEY_SIMPLEX
WHT, BLK = (255, 255, 255), (0, 0, 0)
COL = {"ref": (0, 0, 255), "floor": (255, 160, 0), "up": (0, 200, 0), "box": (0, 215, 255),
       "down": (255, 0, 255), "edge": (0, 0, 255), "bad": (0, 0, 200)}


def detect(img):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250)
    p = cv2.aruco.DetectorParameters(); p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    c, ids, _ = cv2.aruco.ArucoDetector(d, p).detectMarkers(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    return {} if ids is None else {int(i): cc.reshape(4, 2) for i, cc in zip(ids.ravel(), c)}


def label(im, txt, org, col, scale=0.6, th=2, bg=BLK):
    (w, h), b = cv2.getTextSize(txt, F, scale, th)
    x, y = int(org[0]), int(org[1])
    x = min(max(x, 2), im.shape[1] - w - 4)
    cv2.rectangle(im, (x - 3, y - h - 5), (x + w + 3, y + b + 1), bg, -1)
    cv2.putText(im, txt, (x, y), F, scale, col, th, cv2.LINE_AA)


def marker(im, M, i, name, col):
    if i not in M:
        return
    c = M[i].astype(int)
    cv2.polylines(im, [c], True, col, 3, cv2.LINE_AA)
    right = int(c[:, 0].max()) + 8
    cy = int(c[:, 1].mean())
    label(im, f"{i}: {name}", (right, cy + 6), col, 0.6, 2)


def edge(im, y, x0, x1, txt, col=COL["edge"], left=True):
    cv2.line(im, (x0, y), (x1, y), col, 4, cv2.LINE_AA)
    cv2.line(im, (x0, y), (x1, y), WHT, 1, cv2.LINE_AA)
    label(im, txt, (10 if left else x1 + 8, y - 8), col, 0.62, 2)


def arrow_x(im, x, y0, y1):
    cv2.arrowedLine(im, (x, y0), (x, y1), (0, 0, 255), 5, cv2.LINE_AA, tipLength=0.08)
    label(im, "+x (flight)", (x - 60, y1 - 12), (0, 0, 255), 0.6, 2, WHT)


def legend(im, title, lines):
    h = 44 + 30 * len(lines)
    pad = np.full((h, im.shape[1], 3), 255, np.uint8)
    cv2.putText(pad, title, (12, 30), F, 0.7, BLK, 2, cv2.LINE_AA)
    for k, (col, t) in enumerate(lines):
        y = 60 + 30 * k
        cv2.rectangle(pad, (12, y - 14), (30, y + 2), col, -1)
        cv2.putText(pad, t, (40, y), F, 0.52, BLK, 1, cv2.LINE_AA)
    return np.vstack([im, pad])


COMMON = [(COL["ref"], "Every x = HORIZONTAL distance from the CENTRE of marker 27, along the line, tape on the FLOOR."),
          (COL["edge"], "Red lines = edges: measure their x (and the height h where it says so) in cm.")]

# ---------------- photo 7: green strip -> blue paper -> ramp up -> box
im = cv2.imread(f"{SRC}/7.jpg"); M = detect(im); W = im.shape[1]
arrow_x(im, 120, 1150, 870)
marker(im, M, 26, "green strip (known)", (150, 150, 150))
marker(im, M, 27, "REFERENCE x = 0", COL["ref"])
for i in (28, 29):
    marker(im, M, i, f"x{i}", COL["floor"])
for i in (30, 31, 32, 33, 34):
    marker(im, M, i, f"d{i} (along cardboard from A)", COL["up"])
marker(im, M, 35, "x35 (on box)", COL["box"])
edge(im, 752, 150, 640, "A = ramp-up FOOT: x of where cardboard touches floor")
edge(im, 95, 150, 690, "B = ramp-up TOP: x + height hB of cardboard edge")
im = legend(im, "Photo 7: blue paper + RAMP UP", COMMON + [
    (COL["floor"], "x28, x29 = centre of each marker on the blue paper."),
    (COL["up"], "d30..d34 = distance ALONG the cardboard from its bottom edge A to each marker centre."),
    (COL["edge"], "A: x where the ramp meets the floor.   B: x where it meets the box, and hB = height of that edge."),
    (COL["up"], "If the cardboard sags: also its height at the middle (between 32 and 33)."),
])
cv2.imwrite(f"{OUT}/ramp_measure_1_ramp_up.jpg", im, [cv2.IMWRITE_JPEG_QUALITY, 90])

# ---------------- photo 6: top of the ramp up -> black box -> ramp down
im = cv2.imread(f"{SRC}/6.jpg"); M = detect(im)
arrow_x(im, 120, 1180, 880)
for i in (32, 33, 34):
    marker(im, M, i, f"d{i} (ramp up)", COL["up"])
for i in (35, 36, 37, 38, 39):
    marker(im, M, i, f"x{i}", COL["box"])
for i in (40, 41, 42, 43, 44):
    marker(im, M, i, f"d{i}", COL["down"])
marker(im, M, 45, "x45", COL["floor"])
edge(im, 905, 180, 650, "B = box FRONT edge (top of ramp up): x, hB")
edge(im, 340, 180, 650, "C = box BACK edge (top of ramp down): x, hC")
edge(im, 52, 180, 650, "D = ramp-down FOOT: x")
label(im, "H = height of the black box top", (470, 565), COL["box"], 0.65, 2)
im = legend(im, "Photo 6: BLACK BOX between the two ramps", COMMON + [
    (COL["box"], "H = height of the black box's top surface above the floor."),
    (COL["box"], "x35..x39 = centre of each marker on the box top."),
    (COL["edge"], "B, C = x of the box's front and back edges (where the ramps rest); hB, hC = height there."),
    (COL["down"], "d40..d44 = distance ALONG the ramp-down cardboard from its top edge C (see photo 5)."),
])
cv2.imwrite(f"{OUT}/ramp_measure_2_box.jpg", im, [cv2.IMWRITE_JPEG_QUALITY, 90])

# ---------------- photo 5: box -> ramp down -> blue paper
im = cv2.imread(f"{SRC}/5.jpg"); M = detect(im)
arrow_x(im, 110, 1180, 900)
for i in (40, 41, 42, 43, 44):
    marker(im, M, i, f"d{i} (along cardboard from C)", COL["down"])
for i in (45, 46, 47, 48, 49):
    marker(im, M, i, f"x{i}", COL["floor"])
if 50 in M:
    c = M[50].astype(int)
    cv2.line(im, tuple(c[0]), tuple(c[2]), COL["bad"], 5); cv2.line(im, tuple(c[1]), tuple(c[3]), COL["bad"], 5)
    label(im, "50: REMOVE (drone reads ids 0-49 only)", (int(c[:, 0].max()) + 8, int(c[:, 1].mean()) + 6),
          COL["bad"], 0.6, 2, WHT)
label(im, "39 (box, x39 - see photo 6)", (520, 1235), COL["box"], 0.6, 2)
edge(im, 1110, 200, 740, "C = ramp-down TOP: x + height hC")
edge(im, 562, 200, 600, "D = ramp-down FOOT: x of where cardboard touches floor")
im = legend(im, "Photo 5: RAMP DOWN + blue paper", COMMON + [
    (COL["down"], "d40..d44 = distance ALONG the cardboard from its top edge C to each marker centre."),
    (COL["edge"], "C: x where the ramp leaves the box, hC = height of that edge.   D: x where it meets the floor."),
    (COL["floor"], "x45..x49 = centre of each marker on the blue paper."),
    (COL["down"], "If the cardboard sags: also its height at the middle (between 42 and 43)."),
    (COL["bad"], "Marker 50: remove it (all 50 usable ids 0-49 are already on the course)."),
])
cv2.imwrite(f"{OUT}/ramp_measure_3_ramp_down.jpg", im, [cv2.IMWRITE_JPEG_QUALITY, 90])
print("ok")
