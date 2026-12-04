"""Single Arducam B0224 OV9281 (1 MP global shutter, NoIR mono, 110 deg (H) M12 lens) on the Raspberry Pi 4:
grey frames for the ArUco pipeline.

Pi 4 setup (pi/setup_pi.sh): /boot/firmware/config.txt has camera_auto_detect=0 and dtoverlay=ov9281,arducam
(Arducam's OV9281 page); check with `rpicam-still --list-cameras`. The B0224 connects to the Pi 4 CSI port with its
15-pin ribbon cable.

read(attitude_rpy=None, position_ned=None) -> (grey image at the working size, capture time.monotonic())
The arguments are ignored (same call as the simulated camera). The image keeps the sensor orientation; the 90 deg
"portrait" mount is handled by the geometry (perception.geometry.mono_camera_rotation).

mono_camera.rotate_180 (board mounted the other way round): every frame is turned 180 deg here, by the sensor itself
(libcamera Transform hflip + vflip, no CPU cost) or by OpenCV on the fallback path, so everything downstream
(calibration, ArUco, the geometry, the simulator) sees the image the portrait geometry expects.
"""
from __future__ import annotations

import time

import cv2
import numpy as np

from perception.geometry import mono_image_size


class MonoCamera:
    def __init__(self, cfg: dict, fps: float = 30.0, device=None):
        cam = cfg["drone"]["mono_camera"]
        self.sensor = (int(cam["sensor_width"]), int(cam["sensor_height"]))
        self.work = mono_image_size(cam)
        self.rotate_180 = bool(cam.get("rotate_180", False))
        self._sw_rotate = False                          # True when the sensor could not flip (OpenCV fallback)
        self._picam = None
        self._cap = None
        if device is None:
            try:
                from libcamera import Transform
                from picamera2 import Picamera2
                pc = Picamera2()
                conf = pc.create_video_configuration(main={"size": self.sensor, "format": "YUV420"},
                                                     controls={"FrameRate": fps},
                                                     transform=Transform(hflip=self.rotate_180,
                                                                         vflip=self.rotate_180))
                pc.configure(conf)
                # Short fixed exposure: sharp markers while the drone moves (global shutter, no rolling smear).
                # Fixed gain too (otherwise 1.0): brighter indoors without a longer, blurrier exposure.
                pc.set_controls({"AeEnable": False, "ExposureTime": int(cam.get("exposure_us", 3000)),
                                 "AnalogueGain": float(cam.get("analogue_gain", 1.0))})
                pc.start()
                self._picam = pc
                return
            except Exception as e:                       # noqa: BLE001 - fall back to OpenCV below
                print(f"[mono] picamera2 unavailable ({e}); trying OpenCV device 0")
                device = 0
        self._sw_rotate = self.rotate_180
        self._cap = cv2.VideoCapture(device)
        self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.sensor[0])
        self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.sensor[1])
        self._cap.set(cv2.CAP_PROP_FPS, fps)

    def read(self, attitude_rpy=None, position_ned=None):
        if self._picam is not None:
            yuv = self._picam.capture_array("main")
            t = time.monotonic()
            frame = yuv[: self.sensor[1], : self.sensor[0]]   # Y plane = the monochrome image
        else:
            ok, frame = self._cap.read()
            t = time.monotonic()
            if not ok:
                raise RuntimeError("camera read failed")
            if frame.ndim == 3:
                frame = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            if self._sw_rotate:
                frame = cv2.rotate(frame, cv2.ROTATE_180)
        if frame.shape[1] != self.work[0]:
            frame = cv2.resize(frame, self.work, interpolation=cv2.INTER_AREA)
        return np.ascontiguousarray(frame), t

    def close(self):
        if self._picam is not None:
            self._picam.stop()
        if self._cap is not None:
            self._cap.release()
