"""ArucoSource: terrain clearance from ArUco markers glued on the terrain, seen by ONE camera.

    camera frame -> perception.aruco (detect, per-marker pose, known marker size)
      -> points on every visible printed tile, in the level frame (attitude-corrected)
      -> perception.terrain.TerrainMap (registered 1-D height map: clearance under the footprint, step ahead, slope)
      -> perception.filter.HeightFilter (Kalman, outliers, valid flag) -> ClearanceEstimate

Same back end as the stereo VisionSource: only the front end changes (stereo depth -> marker planes). The heights
of the surfaces are MEASURED by the camera; no hand-measured height map is used (brief: vision-based terrain
estimation). The same detections feed the position source of the no-mocap setup through `listeners`.

camera: anything with read(attitude_rpy, position_ned) -> (observations, t) where observations is
[(id, corners)] (sim/marker_camera.SimMarkerCamera) or a grey image (camera/mono.MonoCamera: detected here).
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Callable

import numpy as np

from perception import aruco
from perception.filter import HeightFilter
from perception.geometry import mono_camera_offset, mono_camera_rotation, mono_K
from perception.terrain import TerrainMap

from .base import ClearanceEstimate


@dataclass
class MarkerFrame:
    """One processed camera frame, for the position source (flight/marker_position.py)."""
    t: float                                   # capture time (clock of the source)
    attitude_rpy: tuple[float, float, float]   # attitude used for the level frame
    poses: list = field(default_factory=list)  # [perception.aruco.MarkerPose]
    R_level_cam: np.ndarray | None = None
    cam_offset: np.ndarray | None = None


class ArucoSource:
    def __init__(self, cfg: dict, camera=None, clock: Callable[[], float] = time.monotonic,
                 K: np.ndarray | None = None, dist: np.ndarray | None = None, tile_samples: int = 15,
                 **sim_kwargs):
        """camera None: SimMarkerCamera on cfg's course for camera_source 'simulated' (sim_kwargs: terrain,
        latency_s, pixel_noise_px, miss_rate, seed, pose_fn), camera/mono.MonoCamera for 'real'."""
        self.cfg = cfg
        self.cam_cfg = cfg["drone"]["mono_camera"]
        self.ar = cfg["drone"]["aruco"]
        if camera is None:
            if cfg.get("camera_source", "simulated") == "real":
                from camera.mono import MonoCamera
                camera = MonoCamera(cfg)
                if K is None:
                    from perception.calibration import load_mono_calib
                    K, dist = load_mono_calib(cfg)
            else:
                from sim.marker_camera import SimMarkerCamera
                sim_kwargs.setdefault("terrain", "course")
                camera = SimMarkerCamera(cfg, clock=clock, **sim_kwargs)
        self.camera = camera
        self.K = mono_K(self.cam_cfg) if K is None else K
        self.dist = dist
        self.detector = None
        self.map = TerrainMap(cfg, fill_gaps_m=0.05)     # tiles are sparse: unmapped gaps count conservatively
        self.filter = HeightFilter(timeout_s=cfg["vision_timeout_s"])
        self.tile_samples = tile_samples
        self.listeners: list[Callable[[MarkerFrame], None]] = []
        self.last: ClearanceEstimate | None = None
        self.last_frame: MarkerFrame | None = None
        self._terrain = None
        self.frames = 0
        self.empty_frames = 0

    def _observations(self, frame):
        if isinstance(frame, np.ndarray):                    # real camera: grey image
            if self.detector is None:
                self.detector = aruco.make_detector(self.ar["dictionary"])
            return aruco.detect(frame, self.detector)
        return frame

    def update(self, attitude_rpy, position_ned) -> ClearanceEstimate:
        roll, pitch, _ = attitude_rpy
        frame, t = self.camera.read(attitude_rpy, position_ned)
        obs = self._observations(frame)
        R = mono_camera_rotation(self.cam_cfg, roll, pitch)
        off = mono_camera_offset(self.cam_cfg, roll, pitch)
        poses = aruco.marker_poses(obs, self.K, self.dist, self.ar["marker_size_m"], R,
                                   self.ar["min_side_px"], self.ar["max_view_angle_deg"])
        self.frames += 1
        mf = MarkerFrame(t, tuple(attitude_rpy), poses, R, off)
        self.last_frame = mf
        for cb in self.listeners:
            cb(mf)

        x, z = position_ned[0], position_ned[2]
        if poses:
            pts = np.vstack([aruco.tile_points(p, self.ar["tile_size_m"], self.tile_samples) for p in poses])
            est = self.map.update(pts @ R.T + off, x, z)
            self.map.forget_behind(x)
        else:
            self.empty_frames += 1
            est = None
        h, rate, valid = self.filter.update(t, est.gear_height_m if est is not None and est.valid else None)
        if est is not None and est.valid:
            self._terrain = est
        if not valid or not math.isfinite(h) or self._terrain is None:
            self.last = ClearanceEstimate.invalid(t)
            return self.last
        e = self._terrain
        self.last = ClearanceEstimate(t, h - e.surface_m, rate, e.step_ahead_m, e.step_distance_m, e.slope_rad,
                                      True, est.n_points if est is not None else 0)
        return self.last
