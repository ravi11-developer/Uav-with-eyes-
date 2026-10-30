"""B2: stereo calibration for the Arducam B0266 (2x OV9281, side-by-side frames).

Written by Claude A (Claude B had no repo access overnight; see Night log #20).

Workflow on the real drone (docs/test_plan.md T1):
  1. Lock the M12 focus at ~30 cm first; any later focus change invalidates the calibration.
  2. python -m perception.calibration capture --out calib_imgs/ -n 30
       Move a printed checkerboard (9x6 inner corners, 25 mm squares, on a flat board) through the
       whole field of view at 0.2-0.6 m, tilted in all directions. Frames where both views see the
       full board are kept.
  3. python -m perception.calibration calibrate calib_imgs/
       -> config/stereo_calib.yaml (K1, D1, K2, D2, R, T, R1, R2, P1, P2, Q, RMS, image size)
  4. Check: RMS < 0.5 px, |T| = 60 mm +- 2 mm, rectified row error < 0.5 px (printed).
The depth pipeline loads the maps with load_rectify_maps(cfg).
"""
from __future__ import annotations

import argparse
import glob
from pathlib import Path

import cv2
import numpy as np
import yaml

CALIB_PATH = Path(__file__).resolve().parent.parent / "config" / "stereo_calib.yaml"
PATTERN = (9, 6)          # inner corners
SQUARE_M = 0.025


def board_points(pattern=PATTERN, square=SQUARE_M) -> np.ndarray:
    obj = np.zeros((pattern[0] * pattern[1], 3), np.float32)
    obj[:, :2] = np.mgrid[0:pattern[0], 0:pattern[1]].T.reshape(-1, 2) * square
    return obj


def find_corners(gray: np.ndarray, pattern=PATTERN):
    ok, c = cv2.findChessboardCorners(gray, pattern, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:
        return None
    return cv2.cornerSubPix(gray, c, (5, 5), (-1, -1),
                            (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-4))


def calibrate(pairs, image_size, pattern=PATTERN, square=SQUARE_M) -> dict:
    """pairs: list of (left_gray, right_gray). Returns the calibration dict (also the YAML content)."""
    obj, pl, pr = [], [], []
    for left, right in pairs:
        cl, cr = find_corners(left, pattern), find_corners(right, pattern)
        if cl is not None and cr is not None:
            obj.append(board_points(pattern, square))
            pl.append(cl)
            pr.append(cr)
    if len(obj) < 8:
        raise ValueError(f"only {len(obj)} usable pairs (need >= 8)")
    flags = 0                                             # 5-parameter distortion model (k1 k2 p1 p2 k3)
    _, K1, D1, _, _ = cv2.calibrateCamera(obj, pl, image_size, None, None, flags=flags)
    _, K2, D2, _, _ = cv2.calibrateCamera(obj, pr, image_size, None, None, flags=flags)
    rms, K1, D1, K2, D2, R, T, _, _ = cv2.stereoCalibrate(
        obj, pl, pr, K1, D1, K2, D2, image_size, flags=cv2.CALIB_USE_INTRINSIC_GUESS,
        criteria=(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-6))
    R1, R2, P1, P2, Q, _, _ = cv2.stereoRectify(K1, D1, K2, D2, image_size, R, T, alpha=0)
    # Rectified row error over all detected corners (how well epipolar lines are aligned)
    errs = []
    for a, b in zip(pl, pr):
        ua = cv2.undistortPoints(a, K1, D1, R=R1, P=P1)
        ub = cv2.undistortPoints(b, K2, D2, R=R2, P=P2)
        errs.append(np.abs(ua[:, 0, 1] - ub[:, 0, 1]))
    row_err = np.concatenate(errs)
    return {"image_size": list(image_size), "rms_px": float(rms), "n_pairs": len(obj),
            "baseline_m": float(np.linalg.norm(T)), "row_error_mean_px": float(row_err.mean()),
            "row_error_max_px": float(row_err.max()),
            **{k: v.tolist() for k, v in dict(K1=K1, D1=D1, K2=K2, D2=D2, R=R, T=T, R1=R1, R2=R2, P1=P1, P2=P2, Q=Q).items()}}


def save(calib: dict, path: Path = CALIB_PATH):
    Path(path).write_text(yaml.safe_dump(calib, sort_keys=False))


def rectify_maps(calib: dict):
    size = tuple(calib["image_size"])
    a = {k: np.array(calib[k], dtype=np.float64) for k in ("K1", "D1", "K2", "D2", "R1", "R2", "P1", "P2")}
    m1 = cv2.initUndistortRectifyMap(a["K1"], a["D1"], a["R1"], a["P1"], size, cv2.CV_32FC1)
    m2 = cv2.initUndistortRectifyMap(a["K2"], a["D2"], a["R2"], a["P2"], size, cv2.CV_32FC1)
    return m1, m2


def load_rectify_maps(cfg: dict | None = None, path: Path = CALIB_PATH):
    """Maps for perception.depth.DepthEstimator(rectify_maps=...). Raises if not calibrated yet."""
    if not Path(path).exists():
        raise FileNotFoundError(f"{path} missing: run `python -m perception.calibration calibrate` first")
    return rectify_maps(yaml.safe_load(Path(path).read_text()))


def _capture(out: Path, n: int):
    from camera.arducam import ArducamStereo
    cam = ArducamStereo()
    out.mkdir(parents=True, exist_ok=True)
    kept = 0
    try:
        while kept < n:
            left, right, _ = cam.read()
            if find_corners(left) is not None and find_corners(right) is not None:
                cv2.imwrite(str(out / f"{kept:03d}_left.png"), left)
                cv2.imwrite(str(out / f"{kept:03d}_right.png"), right)
                kept += 1
                print(f"kept {kept}/{n}: move the board")
                import time
                time.sleep(1.0)
    finally:
        cam.close()


def main(argv=None):
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("capture")
    c.add_argument("--out", default="calib_imgs")
    c.add_argument("-n", type=int, default=30)
    k = sub.add_parser("calibrate")
    k.add_argument("folder")
    k.add_argument("--out", default=str(CALIB_PATH))
    a = ap.parse_args(argv)
    if a.cmd == "capture":
        _capture(Path(a.out), a.n)
        return
    lefts = sorted(glob.glob(str(Path(a.folder) / "*_left.png")))
    pairs = [(cv2.imread(f, cv2.IMREAD_GRAYSCALE), cv2.imread(f.replace("_left", "_right"), cv2.IMREAD_GRAYSCALE))
             for f in lefts]
    calib = calibrate(pairs, pairs[0][0].shape[::-1])
    save(calib, Path(a.out))
    print(f"RMS {calib['rms_px']:.3f} px, baseline {calib['baseline_m'] * 1000:.1f} mm, "
          f"rectified row error mean {calib['row_error_mean_px']:.3f} / max {calib['row_error_max_px']:.3f} px, "
          f"{calib['n_pairs']} pairs -> {a.out}")


if __name__ == "__main__":
    main()
