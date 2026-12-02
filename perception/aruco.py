"""ArUco marker detection and per-marker pose, shared by the clearance source and the position source.

    image -> detect() -> [(id, corners 4x2)] -> marker_poses() -> [MarkerPose] (marker plane in the camera frame)

Marker frame (same as the printed sheets, Debug/aruco/make_markers.py): origin at the centre of the black
square, x to the right of the printed marker, y towards its top edge (the arrow, pointed along the course),
z out of the paper. Corner order = OpenCV's: top-left, top-right, bottom-right, bottom-left.

A flat square seen from one view has two pose solutions (IPPE). The terrain's surfaces face up (box tops,
floor, ramps up to ~45 deg), so the solution whose normal points most upward in the level frame is kept.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class MarkerPose:
    id: int
    R: np.ndarray            # marker -> camera rotation (3x3)
    t: np.ndarray            # marker centre in the camera frame (m)
    corners: np.ndarray      # (4, 2) image corners (px)
    side_px: float           # shortest image side (detection quality)
    reproj_px: float         # reprojection error of the chosen solution

    @property
    def normal_cam(self) -> np.ndarray:
        return self.R[:, 2]

    def plane_distance(self) -> float:
        """Camera distance to the marker's plane."""
        return float(abs(self.normal_cam @ self.t))


def object_points(size: float) -> np.ndarray:
    s = size / 2
    return np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float64)


class _LegacyDetector:
    """OpenCV < 4.7 (e.g. Raspberry Pi OS Bookworm's python3-opencv 4.6): same detectMarkers() call."""

    def __init__(self, d, p):
        self.d, self.p = d, p

    def detectMarkers(self, gray):
        return cv2.aruco.detectMarkers(gray, self.d, parameters=self.p)


def make_detector(dictionary: str = "DICT_4X4_50"):
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
    if hasattr(cv2.aruco, "ArucoDetector"):
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX      # sub-pixel corners: better plane distance
        return cv2.aruco.ArucoDetector(d, p)
    p = cv2.aruco.DetectorParameters_create()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return _LegacyDetector(d, p)


def detect(gray: np.ndarray, detector) -> list[tuple[int, np.ndarray]]:
    corners, ids, _ = detector.detectMarkers(gray)
    if ids is None:
        return []
    return [(int(i), c.reshape(4, 2).astype(np.float64)) for i, c in zip(ids.ravel(), corners)]


def _side_px(c: np.ndarray) -> float:
    return float(min(np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)))


def marker_poses(obs, K: np.ndarray, dist: np.ndarray | None, size: float, R_level_cam: np.ndarray,
                 min_side_px: float = 15.0, max_view_angle_deg: float = 75.0) -> list[MarkerPose]:
    """obs: [(id, corners)]. R_level_cam: camera axes in the level frame (perception.geometry), used to pick
    the upward-facing IPPE solution and to drop grazing views."""
    obj = object_points(size)
    dist = np.zeros(5) if dist is None else dist
    up = np.array([0.0, 0.0, 1.0])
    cos_max = math.cos(math.radians(max_view_angle_deg))
    out = []
    for mid, c in obs:
        side = _side_px(c)
        if side < min_side_px:
            continue
        try:
            n, rvecs, tvecs, errs = cv2.solvePnPGeneric(obj, c, K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        except cv2.error:
            continue
        best = None
        for rv, tv, err in zip(rvecs, tvecs, np.ravel(errs) if errs is not None else [0.0] * n):
            if not (np.all(np.isfinite(rv)) and np.all(np.isfinite(tv))) or tv.ravel()[2] <= 0:
                continue
            R, _ = cv2.Rodrigues(rv)
            n_level = R_level_cam @ R[:, 2]
            score = n_level @ up
            if best is None or score > best[0]:
                best = (score, R, tv.ravel().astype(np.float64), float(err))
        if best is None or best[0] < 0.3:            # no upward-facing solution: not a terrain surface
            continue
        _, R, t, err = best
        view = -t / np.linalg.norm(t)                    # marker -> camera direction, camera frame
        if R[:, 2] @ view < cos_max:                     # grazing view: corners unreliable
            continue
        out.append(MarkerPose(mid, R, t, c, side, err))
    return out


def tile_points(pose: MarkerPose, tile: float, n: int = 15) -> np.ndarray:
    """(n*n, 3) points covering the printed tile (black square + white border, flat on the surface) in the
    camera frame. The tile is what the terrain map sees of this surface."""
    g = np.linspace(-tile / 2, tile / 2, n)
    xx, yy = np.meshgrid(g, g)
    pm = np.column_stack([xx.ravel(), yy.ravel(), np.zeros(n * n)])
    return pm @ pose.R.T + pose.t
