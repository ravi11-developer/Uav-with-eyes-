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

Single camera (ArUco setup, Arducam B0224 OV9281 with the 110 deg (H) M12 lens on the Pi 4), with the printed ChArUco board
(Debug/aruco/charuco_calibration_7x10_25mm_A4.pdf: 7 x 10 squares of 25 mm, 18 mm markers, DICT_5X5_100):
  1. Lock the focus first (~30 cm). Measure one printed square; pass it as --square if it is not 25.0 mm.
  2. python -m perception.calibration mono-capture --out mono_imgs/ -n 30   (live picture: http://<pi>:8000/)
       Hold the board at 0.15-0.5 m, tilted, in every part of the image: the CORNERS and EDGES matter most,
       that is where the wide-angle lens distorts (a small board far away only calibrates the centre).
  3. python -m perception.calibration mono-calibrate mono_imgs/ [--square 0.025]
       -> config/mono_calib.yaml (K, D at the capture size, RMS). Check: RMS < 0.5 px.
clearance_sources/aruco.py loads it with load_mono_calib(cfg) (scaled to the 640 px working width).
"""
from __future__ import annotations

import argparse
import glob
from pathlib import Path

import cv2
import numpy as np
import yaml

CALIB_PATH = Path(__file__).resolve().parent.parent / "config" / "stereo_calib.yaml"
MONO_CALIB_PATH = Path(__file__).resolve().parent.parent / "config" / "mono_calib.yaml"
CHARUCO = dict(squares=(7, 10), square_m=0.025, marker_m=0.018, dictionary="DICT_5X5_100")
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


def charuco_board(square_m: float = CHARUCO["square_m"], marker_m: float | None = None):
    """The printed board. marker_m defaults to the printed ratio (18/25 of the square)."""
    marker_m = square_m * CHARUCO["marker_m"] / CHARUCO["square_m"] if marker_m is None else marker_m
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, CHARUCO["dictionary"]))
    return cv2.aruco.CharucoBoard(CHARUCO["squares"], square_m, marker_m, d)


def charuco_corners(gray: np.ndarray, board):
    """(object points, image points) of the detected ChArUco corners, or None if fewer than 8."""
    cc, ci, _, _ = cv2.aruco.CharucoDetector(board).detectBoard(gray)
    if ci is None or len(ci) < 8:
        return None
    obj, img = board.matchImagePoints(cc, ci)
    return obj, img


def calibrate_mono(images, square_m: float = CHARUCO["square_m"]) -> dict:
    """images: grey frames of the ChArUco board. Returns {image_size, K, D, rms_px, n_views}."""
    board = charuco_board(square_m)
    objs, imgs = [], []
    for g in images:
        r = charuco_corners(g, board)
        if r is not None:
            objs.append(r[0])
            imgs.append(r[1])
    if len(objs) < 8:
        raise ValueError(f"only {len(objs)} usable views (need >= 8)")
    size = images[0].shape[::-1]
    # Rational model (k1..k6, p1, p2): the B0224's 110 deg lens has more barrel distortion than the 5-coefficient
    # model fits; the 8-coefficient vector works unchanged with solvePnP / undistortPoints.
    rms, K, D, _, _ = cv2.calibrateCamera(objs, imgs, size, None, None, flags=cv2.CALIB_RATIONAL_MODEL)
    return {"image_size": list(size), "rms_px": float(rms), "n_views": len(objs), "square_m": square_m,
            "K": K.tolist(), "D": D.ravel().tolist()}


def load_mono_calib(cfg: dict, path: Path = MONO_CALIB_PATH):
    """(K, D) scaled to the ArUco working size. Raises if not calibrated yet."""
    from perception.geometry import mono_image_size
    if not Path(path).exists():
        raise FileNotFoundError(f"{path} missing: run `python -m perception.calibration mono-calibrate` first")
    c = yaml.safe_load(Path(path).read_text())
    K = np.array(c["K"], dtype=np.float64)
    s = mono_image_size(cfg["drone"]["mono_camera"])[0] / c["image_size"][0]
    K[:2] *= s
    return K, np.array(c["D"], dtype=np.float64)


def _mono_capture(out: Path, n: int, exposure_us: int | None = 20000, port: int = 8000):
    """Saves a full-resolution frame whenever the ChArUco board is seen (>= 1 s apart). Live picture on
    http://<pi>:<port>/ : green = corners seen now, blue dots = corners already saved (cover the whole image)."""
    import time
    from camera.mono import MonoCamera
    from clearance_sources.base import load_config
    cfg = load_config()
    cam_cfg = cfg["drone"]["mono_camera"]
    cam_cfg["working_width"] = cam_cfg["sensor_width"]          # full resolution
    if exposure_us:
        cam_cfg["exposure_us"] = exposure_us                    # brighter indoors; does not change the lens model
    cam = MonoCamera(cfg)
    stream = None
    if port:
        from tools.bench_aruco import Stream
        stream = Stream(port)
        print(f"live picture: http://<pi address>:{port}/")
    board = charuco_board()
    out.mkdir(parents=True, exist_ok=True)
    saved_pts = []
    kept, t_last = 0, 0.0
    try:
        while kept < n:
            g, _ = cam.read()
            r = charuco_corners(g, board)
            now = time.monotonic()
            if r is not None and now - t_last >= 1.0:
                cv2.imwrite(str(out / f"{kept:03d}.png"), g)
                saved_pts.append(r[1].reshape(-1, 2))
                kept += 1
                t_last = now
                print(f"kept {kept}/{n}: move the board", flush=True)
            if stream:
                v = cv2.cvtColor(g, cv2.COLOR_GRAY2BGR)
                for pts in saved_pts:
                    for x, y in pts:
                        cv2.circle(v, (int(x), int(y)), 3, (255, 120, 0), -1)
                if r is not None:
                    for x, y in r[1].reshape(-1, 2):
                        cv2.circle(v, (int(x), int(y)), 6, (0, 255, 0), 2)
                msg = f"saved {kept}/{n}   board {'SEEN' if r is not None else 'not seen'}"
                cv2.putText(v, msg, (15, 45), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 200, 255), 3, cv2.LINE_AA)
                cv2.putText(v, "blue = covered already: fill the corners and edges", (15, 90),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 120, 0), 2, cv2.LINE_AA)
                stream.push(v)
    finally:
        cam.close()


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
    mc = sub.add_parser("mono-capture")
    mc.add_argument("--out", default="mono_imgs")
    mc.add_argument("-n", type=int, default=25)
    mc.add_argument("--exposure-us", type=int, default=20000, help="brighter for indoor capture (0: config value)")
    mc.add_argument("--port", type=int, default=8000, help="live picture port (0: off)")
    mk = sub.add_parser("mono-calibrate")
    mk.add_argument("folder")
    mk.add_argument("--square", type=float, default=CHARUCO["square_m"], help="measured square size (m)")
    mk.add_argument("--out", default=str(MONO_CALIB_PATH))
    a = ap.parse_args(argv)
    if a.cmd == "capture":
        _capture(Path(a.out), a.n)
        return
    if a.cmd == "mono-capture":
        _mono_capture(Path(a.out), a.n, a.exposure_us, a.port)
        return
    if a.cmd == "mono-calibrate":
        imgs = [cv2.imread(f, cv2.IMREAD_GRAYSCALE) for f in sorted(glob.glob(str(Path(a.folder) / "*.png")))]
        calib = calibrate_mono(imgs, a.square)
        save(calib, Path(a.out))
        print(f"RMS {calib['rms_px']:.3f} px from {calib['n_views']} views, fx {calib['K'][0][0]:.1f} px -> {a.out}")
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
