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

# A pose that rests on ONE marker cannot be cross-checked: a misread or flipped marker gives a wild answer
# (2026-12-04 12:35 flight: one frame put the drone at x 162 / y -36 cm while it was at x 107 / y -4, and the
# EKF-vs-markers jump that followed landed it). The drone moves <= 15 cm/s, so a lone-marker pose this far from
# the last accepted pose of less than JUMP_WINDOW_S ago is dropped (not sent, not used). After JUMP_WINDOW_S
# without an accepted pose the next one is taken whatever it says, so a bad reference cannot lock poses out.
JUMP_M = 0.12
JUMP_WINDOW_S = 0.5


def lone_jump(last: tuple[float, Pose] | None, pose: Pose, t: float,
              max_jump: float = JUMP_M, window: float = JUMP_WINDOW_S) -> bool:
    """True if `pose` (captured at t) rests on a single marker and is more than max_jump from the last
    accepted pose (t_last, pose) of less than `window` s before."""
    if last is None or pose.n >= 2:
        return False
    t_last, p_last = last
    return (t - t_last) < window and float(np.linalg.norm(np.asarray(pose.p) - p_last.p)) > max_jump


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
        self.jumps_rejected = 0                           # lone-marker poses dropped by lone_jump()
        self.last_frame_t = 0.0
        self.last_seen_ids: list[int] = []
        self.unknown_ids: set[int] = set()
        self.proc_ms = 0.0
        self.blind = False                                # SITL failsafe test: pretend no marker is visible
        self.preview = None                               # (frame, [(id, corners)], Pose | None) of the newest frame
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
        if pose is not None and lone_jump(self.latest, pose, t):    # self.latest is only written here
            pose = None
            self.jumps_rejected += 1
        with self.lock:
            self.frames += 1
            self.last_frame_t = time.monotonic()
            self.last_seen_ids = sorted(i for i, _ in obs)
            self.unknown_ids |= {i for i, _ in obs if i not in self.solver.map}
            self.proc_ms = 0.9 * self.proc_ms + 0.1 * 1000 * (time.monotonic() - t0)
            if pose is not None:
                self.frames_with_pose += 1
                self.latest = (t, pose)
            # For the live preview (line_nav --stream): references only, no copy, no drawing here.
            self.preview = (frame, obs, pose)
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
        tiles = [MarkerTile(m.id, m.x, m.y, m.z, m.slope) for m in marker_map.values()]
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


class LivePreview:
    """Live camera picture for the laptop's browser while flying: http://<pi>:<port>/ (MJPEG).

    Runs in its own low-rate thread (default 8 pictures/s): it takes the newest frame the feed already has
    (no extra camera read), draws the markers (green = used for the pose, red = seen but not used) and the
    pose, shrinks it and JPEG-encodes it. The pose loop that feeds the Pixhawk does not wait for it."""

    def __init__(self, feed: MarkerFeed, port: int = 8000, hz: float = 8.0, width: int = 640):
        from tools.bench_aruco import Stream
        self.feed, self.period, self.width = feed, 1.0 / hz, width
        self.stream = Stream(port)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True, name="live-preview")
        self._thread.start()
        import atexit
        atexit.register(self.stop)            # never leave this thread inside OpenCV while Python shuts down

    def _draw(self, frame, obs, pose):
        import cv2
        img = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR) if frame.ndim == 2 else frame.copy()
        used = set(pose.ids) if pose is not None else set()
        for i, c in obs:
            col = (0, 220, 0) if i in used else (0, 0, 255)
            cv2.polylines(img, [c.astype(np.int32).reshape(-1, 1, 2)], True, col, 2)
            cv2.putText(img, str(i), tuple(int(v) for v in c[0]), cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, 2)
        s = img.shape[1] / self.width
        img = cv2.resize(img, (self.width, int(img.shape[0] / s)), interpolation=cv2.INTER_AREA)
        if pose is None:
            txt, col = f"NO POSE  seen {len(obs)}", (0, 0, 255)
        else:
            x, y, z = 100 * pose.p
            txt, col = f"{pose.n} markers  x {x:5.1f} y {y:5.1f} z {z:5.1f} cm  yaw {np.degrees(pose.yaw):6.1f}", \
                (0, 220, 0) if pose.n >= 2 else (0, 200, 255)
        cv2.rectangle(img, (0, 0), (img.shape[1], 26), (0, 0, 0), -1)
        cv2.putText(img, txt, (6, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 1, cv2.LINE_AA)
        return img

    def _run(self):
        while not self._stop.is_set():
            t0 = time.monotonic()
            try:
                with self.feed.lock:
                    pv = self.feed.preview
                if pv is not None and isinstance(pv[0], np.ndarray):
                    self.stream.push(self._draw(*pv))
            except Exception:                            # noqa: BLE001 - the picture must never stop the flight
                pass
            time.sleep(max(0.0, self.period - (time.monotonic() - t0)))

    def stop(self):
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)
        try:
            self.stream.server.shutdown()
            self.stream.server.server_close()
        except Exception:                                # noqa: BLE001
            pass
