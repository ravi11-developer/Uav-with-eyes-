"""B3: rectify -> grayscale -> resize to the working width -> SGBM -> 3D points.

STEREO METHOD, KEPT AS HISTORY (2026-12-01): the drone now uses one OV9281 + ArUco markers
(clearance_sources/aruco.py, camera/mono.py; README.md). This still runs in simulation with clearance_source: vision.

Written by Claude A (Claude B had no repo access overnight; see Night log #20).

At the 320 px working width (f ~ 208.5 px, B = 60 mm) with numDisparities 64 the minimum
range is f*B/64 = 0.195 m, and one pixel of disparity is dZ = Z^2/(f*B): ~5 mm at 0.25 m
(10 cm mode) and ~11 mm at 0.37 m (20 cm mode); sub-pixel SGBM (1/16 px) does better.
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from .geometry import camera_offset, camera_rotation, focal_px


@dataclass
class DepthResult:
    disparity: np.ndarray        # working-size disparity in px (NaN = invalid)
    points_cam: np.ndarray       # (N, 3) OpenCV camera frame, metres
    points_level: np.ndarray     # (N, 3) level FLU frame, origin at the gear bottom below the centre
    pixels: np.ndarray           # (N, 2) working-size (u, v) of each point
    valid_fraction: float = 1.0  # share of pixels with a valid disparity (quality: ~0.7 good, < 0.25 bad)


class DepthEstimator:
    def __init__(self, cfg: dict, rectify_maps=None, block_size: int = 5, stride: int = 2,
                 min_disparity: int = 0):
        """rectify_maps: ((map1x, map1y), (map2x, map2y)) from perception/calibration.py, or None
        for already-rectified input (simulation). stride: keep every n-th pixel as a 3D point."""
        s = cfg["drone"]["stereo"]
        self.cfg = cfg
        self.work_w = s["working_width"]
        self.full_w, self.full_h = s["image_width"], s["image_height"]
        self.work_h = int(round(self.full_h * self.work_w / self.full_w))
        self.f = focal_px(cfg, self.work_w)
        self.cx, self.cy = self.work_w / 2, self.work_h / 2
        self.B = s["baseline_m"]
        self.maps = rectify_maps
        self.stride = stride
        nd = s["num_disparities"]
        self.sgbm = cv2.StereoSGBM_create(
            minDisparity=min_disparity, numDisparities=nd, blockSize=block_size,
            P1=8 * block_size ** 2, P2=32 * block_size ** 2, uniquenessRatio=5,
            speckleWindowSize=50, speckleRange=2, disp12MaxDiff=1, mode=cv2.STEREO_SGBM_MODE_HH)
        self.min_disp = min_disparity + 0.5
        self.max_disp = min_disparity + nd - 1

    def prepare(self, img: np.ndarray, which: int) -> np.ndarray:
        if self.maps is not None:
            mx, my = self.maps[which]
            img = cv2.remap(img, mx, my, cv2.INTER_LINEAR)
        if img.ndim == 3:
            img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        if img.shape[1] != self.work_w:
            img = cv2.resize(img, (self.work_w, self.work_h), interpolation=cv2.INTER_AREA)
        return img

    def disparity(self, left: np.ndarray, right: np.ndarray) -> np.ndarray:
        L, R = self.prepare(left, 0), self.prepare(right, 1)
        d = self.sgbm.compute(L, R).astype(np.float32) / 16.0
        d[(d < self.min_disp) | (d > self.max_disp)] = np.nan
        return d

    def compute(self, left, right, roll: float = 0.0, pitch: float = 0.0) -> DepthResult:
        d = self.disparity(left, right)
        v, u = np.mgrid[0:self.work_h:self.stride, 0:self.work_w:self.stride]
        dd = d[v, u]
        ok = np.isfinite(dd)
        u, v, dd = u[ok].astype(np.float64), v[ok].astype(np.float64), dd[ok].astype(np.float64)
        Z = self.f * self.B / dd
        pc = np.column_stack([(u + 0.5 - self.cx) * Z / self.f, (v + 0.5 - self.cy) * Z / self.f, Z])
        R = camera_rotation(self.cfg["drone"]["camera"]["tilt_deg"], roll, pitch)
        pl = pc @ R.T + camera_offset(self.cfg, roll, pitch)
        return DepthResult(d, pc, pl, np.column_stack([u, v]), float(np.isfinite(d).mean()))
