"""B6: VisionSource - the stereo pipeline behind the shared ClearanceSource interface.

STEREO METHOD, KEPT AS HISTORY (2026-12-01): the drone now uses one OV9281 + ArUco markers
(clearance_sources/aruco.py, camera/mono.py; README.md). This still runs in simulation with clearance_source: vision.

Written by Claude A (Claude B had no repo access overnight; see Night log #20).

    frames (Arducam or renderer) -> perception.depth (SGBM, levelled points)
      -> perception.terrain.TerrainMap (vision-registered map, clearance under footprint, step flag)
      -> perception.filter.HeightFilter (Kalman, outliers, valid flag) -> ClearanceEstimate

camera_source (config/modes.yaml): "simulated" renders the view at the vehicle's TRUE pose with
sim/stereo_renderer over the fake-terrain course (software-in-the-loop); "real" reads the Arducam.
The course is flown along world north with yaw 0, so world x = position_ned[0].
"""
from __future__ import annotations

import math
import time
from typing import Callable

from perception.depth import DepthEstimator
from perception.filter import HeightFilter
from perception.terrain import TerrainMap

from .base import ClearanceEstimate


class SimFrames:
    """Renders the stereo pair the real cameras would see at the given pose."""

    def __init__(self, cfg: dict, terrain="course", texture: str = "cardboard", ir_dots: bool = True,
                 scale: float = 0.25, seed: int = 0, clock: Callable[[], float] = time.monotonic):
        from clearance_sources.fake_terrain import Terrain
        from sim.stereo_renderer import StereoRenderer, StereoRig
        self.terrain = Terrain.named(terrain) if isinstance(terrain, str) else terrain
        self.r = StereoRenderer(StereoRig.from_config(cfg), texture=texture, ir_dots=ir_dots, scale=scale, seed=seed)
        self.clock = clock

    def read(self, attitude_rpy, position_ned):
        roll, pitch, _ = attitude_rpy
        o = self.r.render(self.terrain, position_ned[0], -position_ned[2], roll=roll, pitch=pitch)
        return o["left"], o["right"], self.clock()


class VisionSource:
    def __init__(self, cfg: dict, frames=None, rectify_maps=None, clock: Callable[[], float] = time.monotonic,
                 min_valid_fraction: float = 0.25, **sim_kwargs):
        """frames: object with read(attitude_rpy, position_ned) -> (left, right, t) or read() -> (left, right, t).
        Default: SimFrames for camera_source 'simulated', ArducamStereo for 'real'."""
        self.cfg = cfg
        if frames is None:
            if cfg.get("camera_source", "simulated") == "real":
                from camera.arducam import ArducamStereo
                frames = ArducamStereo()
                if rectify_maps is None:
                    from perception.calibration import load_rectify_maps
                    rectify_maps = load_rectify_maps(cfg)
            else:
                frames = SimFrames(cfg, clock=clock, **sim_kwargs)
        self.frames = frames
        self._pose_aware = isinstance(frames, SimFrames) or hasattr(frames, "pose_aware")
        self.depth = DepthEstimator(cfg, rectify_maps=rectify_maps)
        self.map = TerrainMap(cfg)
        self.filter = HeightFilter(timeout_s=cfg["vision_timeout_s"])
        self.last = None
        self._terrain = None
        self.min_valid_fraction = min_valid_fraction
        self.rejected_frames = 0

    def update(self, attitude_rpy, position_ned) -> ClearanceEstimate:
        roll, pitch, _ = attitude_rpy
        if self._pose_aware:
            left, right, t = self.frames.read(attitude_rpy, position_ned)
        else:
            left, right, t = self.frames.read()
        x, z = position_ned[0], position_ned[2]
        res = self.depth.compute(left, right, roll=roll, pitch=pitch)
        if res.valid_fraction < self.min_valid_fraction:
            # Untextured/dark/noisy view: SGBM still returns some points, but they are garbage
            # (B7: plain grey surface without dots -> 5 % valid pixels, 9.7 cm mean error).
            # Treat as no measurement; the filter times out and the mission hovers.
            self.rejected_frames += 1
            h, rate, valid = self.filter.update(t, None)
            if not valid or self._terrain is None:
                self.last = ClearanceEstimate.invalid(t)
            else:
                e = self._terrain
                self.last = ClearanceEstimate(t, h - e.surface_m, rate, e.step_ahead_m, e.step_distance_m,
                                              e.slope_rad, True, 0)
            return self.last
        est = self.map.update(res.points_level, x, z)
        self.map.forget_behind(x)
        h, rate, valid = self.filter.update(t, est.gear_height_m if est.valid else None)
        if est.valid:
            self._terrain = est                  # a frame without points keeps the last surface/step
        if not valid or not math.isfinite(h) or self._terrain is None:
            self.last = ClearanceEstimate.invalid(t)
            return self.last
        e = self._terrain
        self.last = ClearanceEstimate(t, h - e.surface_m, rate, e.step_ahead_m, e.step_distance_m,
                                      e.slope_rad, True, est.n_points)
        return self.last
