"""Camera calibration for the single OV9281 (ArUco setup).

Single camera (ArUco setup, Arducam B0224 OV9281 with the 110 deg (H) M12 lens on the Pi 4), with the printed ChArUco board
(markers/charuco_calibration_5x7_35mm_A4.pdf: 5 x 7 squares of 35 mm, 26 mm markers, DICT_5X5_100;
the earlier 7 x 10 / 25 mm board had markers too small to detect near the edges of the 110 deg lens):
  1. Lock the focus first (~30 cm). Measure one printed square; pass it as --square if it is not 25.0 mm.
  2. python -m perception.calibration mono-capture --out mono_imgs/ -n 30   (live picture: http://<pi>:8000/)
       Hold the board at 0.15-0.5 m, tilted, in every part of the image: the CORNERS and EDGES matter most,
       that is where the wide-angle lens distorts (a small board far away only calibrates the centre).
  3. python -m perception.calibration mono-calibrate mono_imgs/ [--square 0.035]
       -> config/mono_calib.yaml (K, D at the capture size, RMS, rotate_180). Check: RMS < 0.5 px.
     Set mono_camera.rotate_180 in config/drone.yaml BEFORE step 2: the flip changes K, and load_mono_calib refuses
     a calibration made with the other setting.
clearance_sources/aruco.py loads it with load_mono_calib(cfg) (scaled to the 640 px working width).
"""
from __future__ import annotations

import argparse
import glob
from pathlib import Path

import cv2
import numpy as np
import yaml

MONO_CALIB_PATH = Path(__file__).resolve().parent.parent / "config" / "mono_calib.yaml"
CHARUCO = dict(squares=(5, 7), square_m=0.035, marker_m=0.026, dictionary="DICT_5X5_100")


def save(calib: dict, path: Path = MONO_CALIB_PATH):
    Path(path).write_text(yaml.safe_dump(calib, sort_keys=False))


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
    # Standard 5-coefficient model (k1, k2, p1, p2, k3). 2026-12-03: the rational 8-coefficient model fitted no better
    # (RMS 0.95 vs 1.05 px) but over-fitted (coefficients in the hundreds that cancel; marker height 9.6 cm vs 10.4 cm
    # with std5 and 10.5 measured), so it is no longer used.
    rms, K, D, _, _ = cv2.calibrateCamera(objs, imgs, size, None, None, flags=0)
    return {"image_size": list(size), "rms_px": float(rms), "n_views": len(objs), "square_m": square_m,
            "K": K.tolist(), "D": D.ravel().tolist()}


def load_mono_calib(cfg: dict, path: Path = MONO_CALIB_PATH):
    """(K, D) scaled to the ArUco working size. Raises if not calibrated yet."""
    from perception.geometry import mono_image_size
    if not Path(path).exists():
        raise FileNotFoundError(f"{path} missing: run `python -m perception.calibration mono-calibrate` first")
    c = yaml.safe_load(Path(path).read_text())
    want = bool(cfg["drone"]["mono_camera"].get("rotate_180", False))
    if bool(c.get("rotate_180", False)) != want:
        # A 180 deg flip moves the principal point (cx, cy) to the other side: K would be wrong by cm.
        raise ValueError(f"{path} was calibrated with rotate_180={c.get('rotate_180', False)} but config/drone.yaml "
                         f"has rotate_180={want}: calibrate again with the current setting")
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


def main(argv=None):
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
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
    if a.cmd == "mono-capture":
        _mono_capture(Path(a.out), a.n, a.exposure_us, a.port)
        return
    imgs = [cv2.imread(f, cv2.IMREAD_GRAYSCALE) for f in sorted(glob.glob(str(Path(a.folder) / "*.png")))]
    calib = calibrate_mono(imgs, a.square)
    from clearance_sources.base import load_config
    # The frames came from mono-capture, which flips them when rotate_180 is set: record that with K and D.
    calib["rotate_180"] = bool(load_config()["drone"]["mono_camera"].get("rotate_180", False))
    save(calib, Path(a.out))
    print(f"RMS {calib['rms_px']:.3f} px from {calib['n_views']} views, fx {calib['K'][0][0]:.1f} px -> {a.out}")


if __name__ == "__main__":
    main()
