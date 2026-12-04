"""Camera geometry shared by the renderer (sim) and the perception pipeline.

Level frame: FLU attached to the drone, yaw-free and levelled (x forward, y left, z up),
origin at the **bottom of the landing gear below the drone centre**. Camera frame: OpenCV.
"""
from __future__ import annotations

import math

import numpy as np


def attitude_matrix(roll: float = 0.0, pitch: float = 0.0) -> np.ndarray:
    """Body (FLU) -> level frame for the drone attitude in FRD convention
    (+pitch = nose up, +roll = right side down). Yaw is not needed (level frame is yaw-free)."""
    cp, sp, cr, sr = math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    Ry = np.array([[cp, 0, -sp], [0, 1, 0], [sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])      # +roll: body-left axis tilts up
    return Ry @ Rx


def camera_rotation(tilt_deg: float, roll: float = 0.0, pitch: float = 0.0) -> np.ndarray:
    """Columns = camera x (right), y (down), z (optical) axes expressed in the level FLU frame."""
    t = math.radians(tilt_deg)
    zc = np.array([math.cos(t), 0.0, -math.sin(t)])
    xc = np.array([0.0, -1.0, 0.0])
    yc = np.cross(zc, xc)
    return attitude_matrix(roll, pitch) @ np.column_stack([xc, yc, zc])


def camera_offset(cfg: dict, roll: float = 0.0, pitch: float = 0.0) -> np.ndarray:
    """Left-camera optical centre in the level frame (rotates with the drone about the gear origin,
    which is accurate enough for the few degrees of tilt in slow flight)."""
    c, s = cfg["drone"]["camera"], cfg["drone"]["stereo"]
    body = np.array([c["offset_ahead_of_centre_m"], s["baseline_m"] / 2, c["height_above_gear_bottom_m"]])
    return attitude_matrix(roll, pitch) @ body


def focal_px(cfg: dict, width: int) -> float:
    return (width / 2) / math.tan(math.radians(cfg["drone"]["stereo"]["hfov_deg"] / 2))


# ---- single camera (ArUco setup, cfg["drone"]["mono_camera"]) ----

def mono_camera_rotation(cam: dict, roll: float = 0.0, pitch: float = 0.0) -> np.ndarray:
    """Columns = sensor x (u), y (v), optical z axes in the level FLU frame. Portrait: the board is turned
    90 deg about the optical axis, so the sensor's long side (u) runs along the course."""
    R = camera_rotation(cam["tilt_deg"])              # camera axes in a camera-forward body frame
    if cam.get("portrait", False):
        x, y, z = R[:, 0], R[:, 1], R[:, 2]
        R = np.column_stack([y, -x, z])           # still right-handed: y x (-x) = z
    # Mount roll: the camera turned in its bracket about its own looking direction (+ = its right side down).
    # Measured with line_nav.py --check: the "IMU-camera tilt roll" difference.
    mount_roll = math.radians(cam.get("mount_roll_deg", 0.0))
    R = _mount_yaw(cam) @ attitude_matrix(mount_roll, 0.0) @ R
    return attitude_matrix(roll, pitch) @ R


def _mount_yaw(cam: dict) -> np.ndarray:
    """Which way the camera looks, about the body's z axis (+ = to the left): 0 = out of the Pixhawk's nose,
    180 = out of its tail. The body frame is always the Pixhawk's (its arrow = body +x)."""
    a = math.radians(cam.get("mount_yaw_deg", 0.0))
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def mono_camera_offset(cam: dict, roll: float = 0.0, pitch: float = 0.0) -> np.ndarray:
    """Optical centre in the level frame (origin: gear bottom below the drone centre).
    offset_ahead_of_centre_m is measured along the camera's looking direction (turned by mount_yaw_deg)."""
    body = _mount_yaw(cam) @ np.array([cam["offset_ahead_of_centre_m"], 0.0, cam["height_above_gear_bottom_m"]])
    return attitude_matrix(roll, pitch) @ body


def mono_image_size(cam: dict) -> tuple[int, int]:
    """(width, height) of the working image, sensor orientation (long side = width)."""
    w = int(cam["working_width"])
    return w, int(round(cam["sensor_height"] * w / cam["sensor_width"]))


def mono_K(cam: dict) -> np.ndarray:
    """Ideal pinhole matrix at the working size (the real one comes from perception.calibration)."""
    w, h = mono_image_size(cam)
    f = (w / 2) / math.tan(math.radians(cam["hfov_long_deg"] / 2))
    return np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
