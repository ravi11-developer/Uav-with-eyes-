"""Synthetic feasibility check: can the drone's camera read the 80 mm markers and measure clearance from them?

Renders what the Arducam OV9281 (one eye, 640x400, HFOV 75 deg, tilted --tilt deg down, 0.12 m above the skids)
sees over a flat row of markers at 10 cm and 20 cm clearance, adds blur + sensor noise, then runs the OpenCV
ArUco detector + solvePnP(IPPE_SQUARE) and compares the measured clearance with the truth.

This is a pinhole simulation, NOT a hardware result: real lens distortion, focus, lighting, vibration and
calibration error come on top. It only tells you the geometry and pixel sizes are workable.

Run from the repo root:  .venv/bin/python Debug/aruco/check_detection.py [--tilt 45] [--portrait]
"""
from pathlib import Path

import cv2
import numpy as np

OUT = Path(__file__).resolve().parent
import argparse

AP = argparse.ArgumentParser(description=__doc__.split("\n")[0])
AP.add_argument("--tilt", type=float, default=60.0, help="camera tilt below horizontal, deg")
AP.add_argument("--portrait", action="store_true", help="camera turned 90 deg: the 75 deg side looks along the course")
ARGS = AP.parse_args()
W, H = (400, 640) if ARGS.portrait else (640, 400)
F = 640 / 2 / np.tan(np.radians(75) / 2)      # the long (640 px) side always spans 75 deg
K = np.array([[F, 0, W / 2], [0, F, H / 2], [0, 0, 1]])
TILT = np.radians(ARGS.tilt)
TAG = f"{ARGS.tilt:.0f}deg_{'portrait' if ARGS.portrait else 'landscape'}"
CAM_ABOVE_SKIDS = 0.12
S = 0.08            # marker black-square edge, m
PITCH = 0.10        # marker spacing along the course, m
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)

# world: X forward, Y left, Z up.  camera: x right, y down, z forward
z_c = np.array([np.cos(TILT), 0, -np.sin(TILT)])
x_c = np.array([0, -1.0, 0])
y_c = np.cross(z_c, x_c)
R_WC = np.stack([x_c, y_c, z_c])          # world -> camera rotation (rows = camera axes in world)


def render(h_cam, x_shift, y_shift, rng):
    img = np.full((H, W), 150, np.uint8)  # cardboard grey
    tex = rng.integers(-12, 12, (H, W))   # cardboard texture
    img = np.clip(img.astype(int) + tex, 0, 255).astype(np.uint8)
    cam = np.array([0, 0, h_cam])
    marker_px = 600
    for k in range(-4, 12):                 # markers behind the camera too (a steep or portrait view sees them)
        mid = k + 4
        xc, yc = k * PITCH + 0.05 - x_shift, -y_shift
        m = cv2.aruco.generateImageMarker(DICT, mid, marker_px, borderBits=1)
        pad = int(marker_px * 9 / 80)  # 9 mm white quiet zone
        m = cv2.copyMakeBorder(m, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=235)
        m = np.where(m < 128, 25, 235).astype(np.uint8)  # ink is not pure black, paper not pure white
        full = S * (marker_px + 2 * pad) / marker_px
        # marker image corners (top-left, top-right, bottom-right, bottom-left); top edge = far edge (+X)
        cw = [np.array([xc + full / 2, yc + full / 2, 0]), np.array([xc + full / 2, yc - full / 2, 0]),
              np.array([xc - full / 2, yc - full / 2, 0]), np.array([xc - full / 2, yc + full / 2, 0])]
        pc = [R_WC @ (c - cam) for c in cw]
        if min(p[2] for p in pc) <= 0.01:
            continue
        uv = np.array([[F * p[0] / p[2] + W / 2, F * p[1] / p[2] + H / 2] for p in pc], np.float32)
        src = np.array([[0, 0], [m.shape[1], 0], [m.shape[1], m.shape[0]], [0, m.shape[0]]], np.float32)
        Hm = cv2.getPerspectiveTransform(src, uv)
        warped = cv2.warpPerspective(m, Hm, (W, H), flags=cv2.INTER_AREA, borderValue=0)
        mask = cv2.warpPerspective(np.full(m.shape, 255, np.uint8), Hm, (W, H), borderValue=0)
        img = np.where(mask > 128, warped, img)
    img = cv2.GaussianBlur(img, (0, 0), 0.8)                        # slight defocus / motion
    img = np.clip(img + rng.normal(0, 4, img.shape), 0, 255).astype(np.uint8)  # sensor noise
    return img


SKIPPED = [0]


def measure(img):
    det = cv2.aruco.ArucoDetector(DICT, cv2.aruco.DetectorParameters())
    corners, ids, _ = det.detectMarkers(img)
    obj = np.array([[-S / 2, S / 2, 0], [S / 2, S / 2, 0], [S / 2, -S / 2, 0], [-S / 2, -S / 2, 0]], np.float32)
    heights = []
    if ids is not None:
        for c in corners:
            ok, rvec, tvec = cv2.solvePnP(obj, c.reshape(4, 2), K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok or not np.all(np.isfinite(tvec)) or not np.all(np.isfinite(rvec)):
                SKIPPED[0] += 1          # degenerate pose (marker cut by the image edge etc.): drop it
                continue
            Rm, _ = cv2.Rodrigues(rvec)
            n_cam = Rm[:, 2]                       # marker normal in camera frame
            heights.append(abs(float(n_cam @ tvec.ravel())))  # camera distance to the marker PLANE
    return corners, ids, heights


def main():
    rng = np.random.default_rng(1)
    rows = []
    for clearance in (0.10, 0.20):
        h = clearance + CAM_ABOVE_SKIDS
        errs, counts, frame_errs = [], [], []
        for x_shift in np.linspace(0, PITCH, 11):
            for y_shift in (0.0, 0.05, 0.10):
                img = render(h, x_shift, y_shift, rng)
                _, ids, hs = measure(img)
                counts.append(0 if ids is None else len(ids))
                errs += [hh - h for hh in hs]
                if hs:
                    frame_errs.append(np.median(hs) - h)
        errs = np.array(errs) * 1000
        fe = np.array(frame_errs) * 1000
        rows.append((clearance, min(counts), max(counts), len(errs), np.mean(errs), np.sqrt(np.mean(errs ** 2)),
                     np.max(np.abs(errs)), np.sqrt(np.mean(fe ** 2)), np.max(np.abs(fe))))
        # save one annotated frame for the report
        img = render(h, 0.03, 0.0, rng)
        corners, ids, hs = measure(img)
        vis = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        cv2.aruco.drawDetectedMarkers(vis, corners, ids)
        lines = [f"clearance {clearance * 100:.0f} cm: {0 if ids is None else len(ids)} markers seen"]
        if hs:
            lines.append(f"camera-to-plane {np.median(hs) * 100:.1f} cm (true {h * 100:.1f})")
        for i, line in enumerate(lines):
            cv2.putText(vis, line, (8, 20 + 20 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1, cv2.LINE_AA)
        cv2.imwrite(str(OUT / f"sim_camera_view_{int(clearance * 100)}cm_{TAG}.png"), vis)

    print(f"mount {TAG}   (degenerate poses dropped: {SKIPPED[0]})")
    print("clearance | markers seen (min-max) | per-marker RMS / worst mm | per-frame median RMS / worst mm")
    for c, mn, mx, n, me, rms, worst, frms, fworst in rows:
        print(f"  {c * 100:4.0f} cm  | {mn}-{mx} | {rms:.1f} / {worst:.1f} | {frms:.1f} / {fworst:.1f}")

    # sensitivity: what a 2 % focal-length calibration error does
    print("\nA 2 % error in the calibrated focal length scales every distance by ~2 %: "
          f"{0.02 * (0.10 + CAM_ABOVE_SKIDS) * 1000:.1f} mm at 10 cm mode, "
          f"{0.02 * (0.20 + CAM_ABOVE_SKIDS) * 1000:.1f} mm at 20 cm mode -> calibrate carefully.")


if __name__ == "__main__":
    main()
