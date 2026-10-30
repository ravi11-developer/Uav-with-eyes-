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
