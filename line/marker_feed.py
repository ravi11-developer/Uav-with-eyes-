"""Camera -> ArUco markers -> drone pose, in a background thread, ~30 times a second.

Real drone: camera/mono.MonoCamera (the OV9281 on the Pi 4) + config/mono_calib.yaml (lens calibration).
SITL: sim/marker_camera.SimMarkerCamera, which projects the markers of the map from the simulator's TRUE pose
(same camera geometry, pixel noise, missed detections and delay), so the whole pose code runs as on the drone.

Every pose found is handed to `sender(t_capture, p, R)` at once (the Pixhawk's VISION_POSITION_ESTIMATE).
"""
from __future__ import annotations

import threading
import time

import numpy as np

from perception import aruco
from perception.geometry import mono_camera_rotation, mono_K

from marker_pose import Pose, PoseSolver


class MarkerFeed:
    def __init__(self, cfg: dict, marker_map: dict, sender, attitude_fn, camera=None, K=None, dist=None,
                 fps: float = 30.0):
        """attitude_fn() -> (roll, pitch, yaw) from the IMU: picks the upward-facing marker solution.
        camera: object with read() -> (grey image or [(id, corners)], capture time.monotonic())."""
        self.cam_cfg = cfg["drone"]["mono_camera"]
        self.ar = cfg["drone"]["aruco"]
        self.solver = PoseSolver(self.cam_cfg, marker_map)
        self.sender = sender
        self.attitude_fn = attitude_fn
        self.camera = camera
        self.K = mono_K(self.cam_cfg) if K is None else K
        self.dist = dist
        self.period = 1.0 / fps
        self.detector = None
        self.lock = threading.Lock()
        self.latest: tuple[float, Pose] | None = None     # (capture time, pose)
        self.frames = 0
        self.frames_with_pose = 0
        self.last_frame_t = 0.0
        self.last_seen_ids: list[int] = []
        self.unknown_ids: set[int] = set()
        self.proc_ms = 0.0
        self.blind = False                                # SITL failsafe test: pretend no marker is visible
        self._stop = threading.Event()
        self.error: str | None = None

    def _observations(self, frame):
        if isinstance(frame, np.ndarray):
            if self.detector is None:
                self.detector = aruco.make_detector(self.ar["dictionary"])
            return aruco.detect(frame, self.detector)
        return frame

    def step(self):
        frame, t = self.camera.read()
        t0 = time.monotonic()
        obs = [] if self.blind else self._observations(frame)
        roll, pitch, _ = self.attitude_fn()
        R_level = mono_camera_rotation(self.cam_cfg, roll, pitch)
        poses = aruco.marker_poses(obs, self.K, self.dist, self.ar["marker_size_m"], R_level,
                                   self.ar["min_side_px"], self.ar["max_view_angle_deg"])
        pose = self.solver.solve(poses)
        with self.lock:
            self.frames += 1
            self.last_frame_t = time.monotonic()
            self.last_seen_ids = sorted(i for i, _ in obs)
            self.unknown_ids |= {i for i, _ in obs if i not in self.solver.map}
            self.proc_ms = 0.9 * self.proc_ms + 0.1 * 1000 * (time.monotonic() - t0)
            if pose is not None:
                self.frames_with_pose += 1
                self.latest = (t, pose)
        if pose is not None:
            self.sender(t, pose.p, pose.R)

    def _run(self):
        nxt = time.monotonic()
        while not self._stop.is_set():
            try:
                self.step()
            except Exception as e:                       # noqa: BLE001 - reported by the flight script
                self.error = f"{type(e).__name__}: {e}"
                time.sleep(0.1)
            nxt += self.period
            delay = nxt - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                nxt = time.monotonic()

    def start(self):
        threading.Thread(target=self._run, daemon=True, name="marker-feed").start()
        return self

    def stop(self):
        self._stop.set()

    def current(self) -> tuple[float, Pose] | None:
        """(age_s of the newest pose, pose), or None if no pose yet."""
        with self.lock:
            if self.latest is None:
                return None
            return time.monotonic() - self.latest[0], self.latest[1]

    def counts(self) -> tuple[int, int]:
        with self.lock:
            return self.frames, self.frames_with_pose


class SimCamera:
    """SITL: markers of the map seen from the simulator's true pose (sim/marker_camera.SimMarkerCamera)."""

    def __init__(self, cfg: dict, marker_map: dict, pose_fn, latency_s: float = 0.05, noise_px: float = 0.5,
                 miss_rate: float = 0.05, seed: int = 0):
        from sim.marker_camera import MarkerTile, SimMarkerCamera
        tiles = [MarkerTile(m.id, m.x, m.y, m.z, 0.0) for m in marker_map.values()]
        self.cam = SimMarkerCamera(cfg, "flat", markers=tiles, pose_fn=pose_fn, latency_s=latency_s,
                                   pixel_noise_px=noise_px, miss_rate=miss_rate, seed=seed, clock=time.monotonic)

    def read(self):
        return self.cam.read()


class RealCamera:
    """The OV9281 on the Pi (camera/mono.MonoCamera); grey image at the working size."""

    def __init__(self, cfg: dict, fps: float = 30.0):
        from camera.mono import MonoCamera
        self.cam = MonoCamera(cfg, fps=fps)

    def read(self):
        return self.cam.read()
