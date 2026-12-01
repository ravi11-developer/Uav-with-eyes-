"""Real capture from the Arducam B0266 stereo kit (2x OV9281 on the CamArray HAT) on the Pi 5.

STEREO METHOD, KEPT AS HISTORY (2026-12-01): the drone now uses one OV9281 + ArUco markers
(clearance_sources/aruco.py, camera/mono.py; README.md). This still runs in simulation with clearance_source: vision.

Written by Claude A to Arducam's docs; it cannot be tested before the hardware arrives (day-1 check).
The HAT merges both sensors into ONE side-by-side frame (hardware-synchronised), so a single
capture gives a perfectly simultaneous pair: left half = camera on HAT port A (left, see docs/wiring.md).

Pi 5 / Bookworm: libcamera via picamera2 with dtoverlay=arducam-pivariety (pi/setup_pi.sh).
Fallback: any V4L2/OpenCV device that delivers the side-by-side frame.
"""
from __future__ import annotations

import time

import numpy as np


def split_side_by_side(frame: np.ndarray):
    """(H, 2W[, C]) side-by-side frame -> (left, right) grayscale uint8."""
    if frame.ndim == 3:
        frame = frame[..., 0] if frame.shape[2] in (1, 3, 4) else frame.mean(axis=2).astype(np.uint8)
    w = frame.shape[1] // 2
    return np.ascontiguousarray(frame[:, :w]), np.ascontiguousarray(frame[:, w:])


class ArducamStereo:
    """read() -> (left, right, t_monotonic). Combined frame 2560x800 (two 1280x800 OV9281)."""

    def __init__(self, size=(2560, 800), fps: float = 30.0, exposure_us: int | None = 4000,
                 gain: float | None = None, device=None):
        self.size = size
        self._picam = None
        self._cap = None
        if device is None:
            try:
                from picamera2 import Picamera2
                cam = Picamera2()
                cfg = cam.create_video_configuration(main={"size": size, "format": "YUV420"},
                                                     controls={"FrameRate": fps})
                cam.configure(cfg)
                ctrl = {}
                if exposure_us is not None:              # short exposure: no motion blur, the IR dots stay sharp
                    ctrl.update(AeEnable=False, ExposureTime=int(exposure_us))
                if gain is not None:
                    ctrl["AnalogueGain"] = float(gain)
                if ctrl:
                    cam.set_controls(ctrl)
                cam.start()
                self._picam = cam
                return
            except Exception as e:                       # noqa: BLE001 - fall back to OpenCV below
                print(f"[arducam] picamera2 unavailable ({e}); trying OpenCV device 0")
                device = 0
        import cv2
        self._cap = cv2.VideoCapture(device)
        self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
        self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
        self._cap.set(cv2.CAP_PROP_FPS, fps)

    def read(self):
        if self._picam is not None:
            yuv = self._picam.capture_array("main")
            t = time.monotonic()
            frame = yuv[: self.size[1], : self.size[0]]  # Y plane = monochrome image
        else:
            ok, frame = self._cap.read()
            t = time.monotonic()
            if not ok:
                raise RuntimeError("camera read failed")
        left, right = split_side_by_side(frame)
        return left, right, t

    def close(self):
        if self._picam is not None:
            self._picam.stop()
        if self._cap is not None:
            self._cap.release()
