"""Simulated ArUco camera: what the single OV9281 would detect from the drone's TRUE pose.

- layout_markers(): places the printed tiles on a fake-terrain course the way a person would glue them: on
  every flat or sloped surface, evenly, one every pitch_m, never across an edge (Debug/Indoor_Autonomy_ArUco.md).
- SimMarkerCamera.read(): projects every marker's 4 corners into the working image (mono geometry from
  config/drone.yaml), keeps markers that are fully in view, not hidden by a box face, facing the camera, not
  too oblique, and large enough; adds pixel noise and random misses; returns them after the camera latency.
  This replaces image rendering + detection in the SITL loop (fast enough for real time). The image path is
  covered by render_image() + perception.aruco.detect() in the tests.

Frames: world = course FLU (x along the course, y left, z up, floor z = 0). Poses come in the course NED frame
of the Vehicle interface: (x, y right, z down, roll, pitch, yaw relative to the course).
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Callable

import cv2
import numpy as np

from clearance_sources.fake_terrain import Terrain
from perception.geometry import mono_camera_offset, mono_camera_rotation, mono_image_size, mono_K


@dataclass(frozen=True)
class MarkerTile:
    id: int
    x: float           # centre, along the course (m)
    y: float           # centre, + left (m)
    z: float           # centre height (m)
    slope: float       # surface slope along x (rad, + rising)

    def axes(self):
        """Marker frame axes in the world: x right of the print, y = arrow (along the course), z up."""
        c, s = math.cos(self.slope), math.sin(self.slope)
        xm = np.array([0.0, -1.0, 0.0])
        ym = np.array([c, 0.0, s])
        return xm, ym, np.cross(xm, ym)

    def corners(self, size: float) -> np.ndarray:
        """(4, 3) world corners of the black square, OpenCV order (TL, TR, BR, BL)."""
        xm, ym, _ = self.axes()
        o = np.array([self.x, self.y, self.z])
        h = size / 2
        return np.array([o - h * xm + h * ym, o + h * xm + h * ym, o + h * xm - h * ym, o - h * xm - h * ym])


def _pieces(terrain: Terrain, x_start: float, x_end: float):
    """Planar pieces (x0, x1, h0, h1) covering [x_start, x_end]: the features plus the floor between them."""
    feats = sorted(terrain.features, key=lambda f: f.x0)
    out, x = [], x_start
    for f in feats:
        if f.x1 <= x_start or f.x0 >= x_end:
            continue
        if f.x0 > x:
            out.append((x, f.x0, 0.0, 0.0))
        out.append((max(f.x0, x_start), min(f.x1, x_end), f.height(max(f.x0, x_start)), f.height(min(f.x1, x_end))))
        x = f.x1
    if x < x_end:
        out.append((x, x_end, 0.0, 0.0))
    return out


def layout_markers(terrain: Terrain, x_start: float = -0.3, x_end: float = 7.0, pitch: float = 0.10,
                   tile: float = 0.098, margin: float = 0.001, first_id: int = 0) -> list[MarkerTile]:
    """Tiles on each planar piece, none across an edge: the first and last flush with the piece's edges (so the
    whole surface is mapped up to its edges), the others evenly between, at most `pitch` apart. A piece shorter
    than two tiles gets one tile in its middle."""
    out, mid = [], first_id
    for x0, x1, h0, h1 in _pieces(terrain, x_start, x_end):
        run = x1 - x0
        if run <= 0:
            continue
        slope = math.atan2(h1 - h0, run)
        L, step = tile * math.cos(slope), pitch * math.cos(slope)
        usable = run - 2 * margin
        if usable < L:
            continue
        n = int(math.ceil((usable - L) / step - 1e-9)) + 1
        while n > 1 and (usable - L) / (n - 1) < L:      # tiles must not overlap
            n -= 1
        if n == 1:
            centres = [x0 + run / 2]
        else:
            centres = list(np.linspace(x0 + margin + L / 2, x1 - margin - L / 2, n))
        for xc in centres:
            xc = round(float(xc), 4)
            out.append(MarkerTile(mid, xc, 0.0, h0 + (h1 - h0) * (xc - x0) / run, slope))
            mid += 1
    return out


class SimMarkerCamera:
    """read(attitude_rpy, position_ned) -> (observations [(id, corners)], capture time).

    pose_fn: callable returning the TRUE pose (x, y, z, roll, pitch, yaw) in the course NED frame (SITL:
    flight/bridge.MavlinkBridge.true_pose). None: the pose passed to read() is taken as the truth (Python model)."""

    def __init__(self, cfg: dict, terrain: str | Terrain, markers: list[MarkerTile] | None = None,
                 pose_fn: Callable[[], tuple] | None = None, latency_s: float = 0.05,
                 pixel_noise_px: float = 0.3, miss_rate: float = 0.02, seed: int = 0,
                 clock: Callable[[], float] | None = None):
        self.cam = cfg["drone"]["mono_camera"]
        self.ar = cfg["drone"]["aruco"]
        self.terrain = Terrain.named(terrain) if isinstance(terrain, str) else terrain
        self.markers = markers if markers is not None else layout_markers(
            self.terrain, pitch=self.ar["pitch_m"], tile=self.ar["tile_size_m"])
        self._world_corners = {m.id: m.corners(self.ar["marker_size_m"]) for m in self.markers}
        self._normals = {m.id: m.axes()[2] for m in self.markers}
        self.K = mono_K(self.cam)
        self.size = mono_image_size(self.cam)
        self.pose_fn = pose_fn
        self.latency = latency_s
        self.noise = pixel_noise_px
        self.miss = miss_rate
        self.rng = np.random.default_rng(seed)
        self.clock = clock
        self._hist: deque = deque()
        self.cos_max = math.cos(math.radians(self.ar["max_view_angle_deg"]))

    # -- geometry --
    def camera_pose(self, pose):
        """(R world<-camera, camera centre) for a course-NED pose."""
        x, y, z, roll, pitch, yaw = pose
        cy, sy = math.cos(-yaw), math.sin(-yaw)             # NED yaw (+ right) -> FLU rotation about z
        Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1.0]])
        R = Rz @ mono_camera_rotation(self.cam, roll, pitch)
        C = np.array([x, -y, -z]) + Rz @ mono_camera_offset(self.cam, roll, pitch)
        return R, C

    def _occluded(self, C: np.ndarray, P: np.ndarray, n: int = 24) -> bool:
        """Line of sight blocked by the terrain (the course is extruded along y, so x-z is enough)."""
        for s in np.linspace(0.0, 1.0, n, endpoint=False)[1:]:
            q = C + s * (P - C)
            if q[2] < self.terrain.height(float(q[0])) - 0.002:
                return True
        return False

    def project(self, pose, noise: bool = True):
        R, C = self.camera_pose(pose)
        w, h = self.size
        out = []
        for m in self.markers:
            Pw = self._world_corners[m.id]
            if np.linalg.norm(Pw.mean(axis=0)[:2] - C[:2]) > 2.0:
                continue
            pc = (Pw - C) @ R                               # world -> camera
            if (pc[:, 2] <= 0.02).any():
                continue
            uv = (pc[:, :2] / pc[:, 2:3]) * self.K[0, 0] + self.K[:2, 2]
            if (uv[:, 0] < 4).any() or (uv[:, 0] > w - 4).any() or (uv[:, 1] < 4).any() or (uv[:, 1] > h - 4).any():
                continue
            view = C - Pw.mean(axis=0)
            if self._normals[m.id] @ view / np.linalg.norm(view) < self.cos_max:
                continue
            if any(self._occluded(C, P) for P in Pw):
                continue
            side = min(np.linalg.norm(uv[i] - uv[(i + 1) % 4]) for i in range(4))
            if side < self.ar["min_side_px"]:
                continue
            if noise:
                if self.rng.random() < self.miss:
                    continue
                uv = uv + self.rng.normal(0.0, self.noise, uv.shape)
            out.append((m.id, uv))
        return out

    # -- camera interface --
    def read(self, attitude_rpy=None, position_ned=None):
        if self.pose_fn is not None:
            pose = self.pose_fn()
        else:
            pose = (*position_ned, *(attitude_rpy[:2] if attitude_rpy else (0.0, 0.0)), 0.0)
        t = self.clock() if self.clock else 0.0
        self._hist.append((t, pose))
        while len(self._hist) > 1 and self._hist[1][0] <= t - self.latency:
            self._hist.popleft()
        t_cap, pose_cap = self._hist[0]
        return self.project(pose_cap), t_cap


def render_image(cam_sim: SimMarkerCamera, pose, dictionary: str = "DICT_4X4_50", seed: int = 0) -> np.ndarray:
    """Grey working image of the printed tiles on cardboard at `pose` (for detection tests; no occlusion)."""
    rng = np.random.default_rng(seed)
    w, h = cam_sim.size
    img = np.clip(150 + rng.integers(-12, 12, (h, w)), 0, 255).astype(np.uint8)
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
    R, C = cam_sim.camera_pose(pose)
    size, tile = cam_sim.ar["marker_size_m"], cam_sim.ar["tile_size_m"]
    px = 600
    pad = int(round(px * (tile - size) / 2 / size))
    for m in cam_sim.markers:
        if m.id >= 50:
            continue
        xm, ym, _ = m.axes()
        o = np.array([m.x, m.y, m.z])
        ht = tile / 2
        Pw = np.array([o - ht * xm + ht * ym, o + ht * xm + ht * ym, o + ht * xm - ht * ym, o - ht * xm - ht * ym])
        pc = (Pw - C) @ R
        if (pc[:, 2] <= 0.02).any():
            continue
        uv = ((pc[:, :2] / pc[:, 2:3]) * cam_sim.K[0, 0] + cam_sim.K[:2, 2]).astype(np.float32)
        mk = cv2.aruco.generateImageMarker(d, m.id, px, borderBits=1)
        mk = cv2.copyMakeBorder(mk, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)
        mk = np.where(mk < 128, 25, 235).astype(np.uint8)
        src = np.array([[0, 0], [mk.shape[1], 0], [mk.shape[1], mk.shape[0]], [0, mk.shape[0]]], np.float32)
        H = cv2.getPerspectiveTransform(src, uv)
        warped = cv2.warpPerspective(mk, H, (w, h), flags=cv2.INTER_AREA)
        mask = cv2.warpPerspective(np.full(mk.shape, 255, np.uint8), H, (w, h))
        img = np.where(mask > 128, warped, img)
    img = cv2.GaussianBlur(img, (0, 0), 0.7)
    return np.clip(img + rng.normal(0, 3, img.shape), 0, 255).astype(np.uint8)
