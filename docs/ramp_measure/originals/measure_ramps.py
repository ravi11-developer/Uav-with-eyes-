"""Measure the ramp extension (markers 28..49) from three overlapping phone photos (docs/ramp_measure/originals).

One bundle adjustment over all three photos: per photo the focal length f (principal point = image centre, no
distortion) and the camera pose; per marker its position on its surface and its in-plane rotation; the ramps'
foot x and angle. Known: marker size 76 mm, markers 26 / 27 at their map positions (green strip, floor), box top
27 cm, both ramps 0 -> 27 cm and straight. Markers on a ramp are tilted with it (same frame as
line/marker_pose.course_marker_rotation).

    .venv/bin/python docs/ramp_measure/originals/measure_ramps.py
"""
import sys
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares

HERE = Path(__file__).resolve().parent
PHOTOS = {"p7": HERE / "photo7_ramp_up.jpg", "p6": HERE / "photo6_box.jpg", "p5": HERE / "photo5_ramp_down.jpg"}
S = 0.076
H = 0.27
FIXED = {26: (2.868, -0.007), 27: (2.964, -0.009)}           # line/markers_terrain.yaml (floor)
FLOOR = [28, 29, 45, 46, 47, 48, 49]
BOX = [35, 36, 37, 38, 39]
UP = [30, 31, 32, 33, 34]
DOWN = [40, 41, 42, 43, 44]
FREE = FLOOR + BOX + UP + DOWN
OBJ = np.array([[-S / 2, S / 2], [S / 2, S / 2], [S / 2, -S / 2], [-S / 2, -S / 2]])
OBJ3 = np.column_stack([OBJ, np.zeros(4)])


def detect(path):
    img = cv2.imread(str(path))
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    p = cv2.aruco.DetectorParameters(); p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    c, ids, _ = cv2.aruco.ArucoDetector(d, p).detectMarkers(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    keep = set(FREE) | set(FIXED)
    return img.shape[:2], {int(i): cc.reshape(4, 2).astype(float) for i, cc in zip(ids.ravel(), c) if int(i) in keep}


def R_cm(slope, th):
    """Marker axes in the course frame: glued on a surface rising by `slope` along +x, turned by th in its plane."""
    c, s = np.cos(slope), np.sin(slope)
    Rs = np.array([[0.0, c, -s], [-1.0, 0.0, 0.0], [0.0, s, c]])
    ct, st = np.cos(th), np.sin(th)
    return Rs @ np.array([[ct, -st, 0.0], [st, ct, 0.0], [0.0, 0.0, 1.0]])


def K_of(f, hw):
    return np.array([[f, 0, hw[1] / 2], [0, f, hw[0] / 2], [0, 0, 1.0]])


OBS = {k: detect(p) for k, p in PHOTOS.items()}
for k, (hw, C) in OBS.items():
    print(f"{k}: {hw[1]}x{hw[0]}, markers {sorted(C)}")

# ---------------- parameter layout
names = []
for k in OBS:
    names += [f"{k}.f", *(f"{k}.r{i}" for i in range(3)), *(f"{k}.t{i}" for i in range(3))]
for j in FREE:
    names += [f"m{j}.x", f"m{j}.y", f"m{j}.th"]
names += ["A", "alpha", "C", "beta"]                      # ramp-up foot x + angle; ramp-down top x + angle
names += ["th26", "th27"]
IX = {n: i for i, n in enumerate(names)}


def marker_pose(x, j):
    """(centre, R) of marker j in the course frame."""
    if j in FIXED:
        cx, cy = FIXED[j]
        return np.array([cx, cy, 0.0]), R_cm(0.0, x[IX[f"th{j}"]])
    mx, my, th = x[IX[f"m{j}.x"]], x[IX[f"m{j}.y"]], x[IX[f"m{j}.th"]]
    if j in FLOOR:
        return np.array([mx, my, 0.0]), R_cm(0.0, th)
    if j in BOX:
        return np.array([mx, my, H]), R_cm(0.0, th)
    if j in UP:
        a = x[IX["alpha"]]
        return np.array([mx, my, (mx - x[IX["A"]]) * np.tan(a)]), R_cm(a, th)
    b = x[IX["beta"]]                                      # DOWN
    return np.array([mx, my, H - (mx - x[IX["C"]]) * np.tan(b)]), R_cm(-b, th)


def corners_w(x, j):
    c, R = marker_pose(x, j)
    return c + (R[:, :2] @ OBJ.T).T


def resid(x):
    out = []
    for k, (hw, C) in OBS.items():
        f, rv, tv = x[IX[f"{k}.f"]], x[IX[f"{k}.r0"]:IX[f"{k}.r0"] + 3], x[IX[f"{k}.t0"]:IX[f"{k}.t0"] + 3]
        for j, uv in C.items():
            pr, _ = cv2.projectPoints(corners_w(x, j), rv, tv, K_of(f, hw), None)
            out.append((pr.reshape(4, 2) - uv).ravel())
    return np.concatenate(out)


# ---------------- initial guess: chain the photos with PnP
x0 = np.zeros(len(names))
x0[IX["A"]], x0[IX["alpha"]] = 3.20, np.arctan(H / 0.50)
x0[IX["C"]], x0[IX["beta"]] = 4.30, np.arctan(H / 0.50)
known = {}                                                 # marker id -> world corners (init)


def set_cam(k, rv, tv, f=1000.0):
    x0[IX[f"{k}.f"]] = f
    x0[IX[f"{k}.r0"]:IX[f"{k}.r0"] + 3] = rv.ravel()
    x0[IX[f"{k}.t0"]:IX[f"{k}.t0"] + 3] = tv.ravel()


def init_from(k, ref_ids):
    hw, C = OBS[k]
    W = np.concatenate([known[j] for j in ref_ids]); I = np.concatenate([C[j] for j in ref_ids])
    ok, rv, tv = cv2.solvePnP(W, I, K_of(1000.0, hw), None, flags=cv2.SOLVEPNP_SQPNP)
    set_cam(k, rv, tv)
    Rc, _ = cv2.Rodrigues(rv)
    for j, uv in C.items():
        if j in known or j in FIXED:
            continue
        _, rvs, tvs, _ = cv2.solvePnPGeneric(OBJ3, uv, K_of(1000.0, hw), None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        cw = Rc.T @ (tvs[0].ravel() - tv.ravel())
        x0[IX[f"m{j}.x"]], x0[IX[f"m{j}.y"]] = cw[0], cw[1]
        known[j] = corners_w(x0, j)


for j in FIXED:
    known[j] = corners_w(x0, j)
init_from("p7", [26, 27])
ups = [j for j in UP if j in OBS["p7"][1]]
init_from("p6", [j for j in UP + BOX if j in known and j in OBS["p6"][1]])
init_from("p5", [j for j in DOWN + [45] if j in known and j in OBS["p5"][1]])

sol = least_squares(resid, x0, loss="soft_l1", f_scale=1.0, x_scale="jac", max_nfev=20000)
x = sol.x
r = resid(x)
print(f"\nfit: reprojection rms {np.sqrt(np.mean(r ** 2)):.2f} px, max {np.abs(r).max():.2f} px")
for k in OBS:
    rv = x[IX[f"{k}.r0"]:IX[f"{k}.r0"] + 3]; tv = x[IX[f"{k}.t0"]:IX[f"{k}.t0"] + 3]
    Rc, _ = cv2.Rodrigues(rv); cam = -Rc.T @ tv
    print(f"  {k}: f {x[IX[f'{k}.f']]:.0f} px, camera at x {100 * cam[0]:.0f} y {100 * cam[1]:.0f} z {100 * cam[2]:.0f} cm")

A, al, Cx, be = x[IX["A"]], x[IX["alpha"]], x[IX["C"]], x[IX["beta"]]
B, D = A + H / np.tan(al), Cx + H / np.tan(be)
print(f"\nramp up:   foot A x {100 * A:.1f} -> top B x {100 * B:.1f} cm, {np.degrees(al):.1f} deg")
print(f"box top:   B x {100 * B:.1f} .. C x {100 * Cx:.1f} cm ({100 * (Cx - B):.1f} cm long), 27 cm")
print(f"ramp down: top C x {100 * Cx:.1f} -> foot D x {100 * D:.1f} cm, {np.degrees(be):.1f} deg")
print("\n id  surface      x(cm)   y(cm)   z(cm)  slope(deg)  turned(deg)  step(cm)  rms(px)")
prev = FIXED[27][0]
per = {}
for k, (hw, Cd) in OBS.items():
    pass
for j in sorted(FREE):
    c, _ = marker_pose(x, j)
    surf = "floor" if j in FLOOR else "box" if j in BOX else "ramp up" if j in UP else "ramp down"
    slope = np.degrees(al) if j in UP else -np.degrees(be) if j in DOWN else 0.0
    th = (np.degrees(x[IX[f"m{j}.th"]]) + 180) % 360 - 180
    seen = [k for k in OBS if j in OBS[k][1]]
    print(f" {j:2d}  {surf:10s} {100 * c[0]:7.1f} {100 * c[1]:7.1f} {100 * c[2]:7.1f}  {slope:8.1f}  {th:9.1f}"
          f"   {100 * (c[0] - prev):6.1f}   seen in {','.join(seen)}")
    prev = c[0]
np.save(HERE / "measure_ramps_solution.npy", x)
