"""Horizontal position + heading from the ArUco markers (no-mocap setup: no GPS, no optical flow indoors).

The camera frames are the ones the clearance source already processes (clearance_sources/aruco.py calls the
listeners with every MarkerFrame). For each visible marker with a known map position:

    camera offset from the marker, level frame   = -R_level_cam @ t          (t: marker centre in the camera frame)
    drone heading relative to the course (NED)   = angle of the marker's arrow (+y) seen in the level frame
    drone (gear centre) course position           = marker (x, y) + yaw-rotated (camera offset - camera mount offset)

The map holds only X, Y of each marker (tape-measured on the real course, config/markers_course.yaml). Heights are
NOT used: each surface's height is still measured by the camera (clearance_sources/aruco.py). The median over all
visible markers is sent as VISION_POSITION_ESTIMATE (bridge.send_vision_position, VISO_TYPE 1) with the capture time;
the EKF delay is VISO_DELAY_MS (ardupilot/params_pushpak.parm).

Course frame: x along the course (the printed arrows), y to the right, origin = the start mark (where the drone is
armed). Place the drone on the start mark facing the course.
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import yaml

MAP_PATH = Path(__file__).resolve().parent.parent / "config" / "markers_course.yaml"


def load_marker_map(path: Path = MAP_PATH) -> dict[int, tuple[float, float]]:
    """{id: (x, y)} in metres, course frame (y + right)."""
    d = yaml.safe_load(Path(path).read_text())
    return {int(m["id"]): (float(m["x"]), float(m.get("y", 0.0))) for m in d["markers"]}


def drone_pose_from_frame(frame, marker_map: dict, cam_offset_level: np.ndarray, outlier_m: float = 0.05):
    """(x, y, yaw, n_used) of the drone (gear centre, course frame, yaw relative to the course, NED sense) from
    one MarkerFrame, or None when no mapped marker is visible."""
    R = frame.R_level_cam
    xs, ys, yaws = [], [], []
    for p in frame.poses:
        if p.id not in marker_map:
            continue
        arrow = R @ p.R[:, 1]                        # marker +y (printed arrow = course +x) in the level frame
        phi = math.atan2(arrow[1], arrow[0])         # course direction seen from the drone (FLU, + left)
        yaw = phi                                    # drone heading relative to the course, NED sense (+ right)
        rel = -R @ p.t - cam_offset_level            # gear centre relative to the marker, level frame (FLU)
        c, s = math.cos(-yaw), math.sin(-yaw)        # level (drone heading) -> course FLU
        dx, dy_left = c * rel[0] - s * rel[1], s * rel[0] + c * rel[1]
        mx, my = marker_map[p.id]
        xs.append(mx + dx)
        ys.append(my - dy_left)                      # course y is + right
        yaws.append(yaw)
    if not xs:
        return None
    xs, ys, yaws = np.array(xs), np.array(ys), np.array(yaws)
    mx, my = np.median(xs), np.median(ys)
    keep = np.hypot(xs - mx, ys - my) < outlier_m
    if keep.sum() == 0:
        keep[:] = True
    yaw = math.atan2(np.sin(yaws[keep]).mean(), np.cos(yaws[keep]).mean())
    return float(np.median(xs[keep])), float(np.median(ys[keep])), yaw, int(keep.sum())


class MarkerPositionSource:
    """Listener on the ArUco clearance source: every processed frame -> VISION_POSITION_ESTIMATE."""

    def __init__(self, cfg: dict, vehicle, clearance_source, markers=None, map_path: Path | None = None, **_):
        """markers: [sim.marker_camera.MarkerTile] (simulation: the generated layout); otherwise the tape-measured
        map in config/markers_course.yaml."""
        if clearance_source is None or not hasattr(clearance_source, "listeners"):
            raise ValueError("position_source aruco needs clearance_source aruco (the same camera frames)")
        self.vehicle = vehicle
        self.src = clearance_source
        if markers is not None:
            self.map = {m.id: (m.x, -m.y) for m in markers}      # MarkerTile y is + left
        else:
            self.map = load_marker_map(map_path or MAP_PATH)
        self.sent = 0
        self.no_marker_frames = 0
        self.used = []
        self.last = None

    def __call__(self, frame):
        est = drone_pose_from_frame(frame, self.map, frame.cam_offset)
        if est is None:
            self.no_marker_frames += 1
            return
        x, y, yaw, n = est
        self.last = (frame.t, x, y, yaw, n)
        self.used.append(n)
        self.vehicle.send_vision_position(x, y, None, yaw, frame.t)
        self.sent += 1

    def start(self):
        if self not in self.src.listeners:
            self.src.listeners.append(self)

    def stop(self):
        if self in self.src.listeners:
            self.src.listeners.remove(self)

    def stats(self) -> dict:
        return {"pos_msgs_sent": self.sent, "pos_no_marker_frames": self.no_marker_frames,
                "pos_markers_used_mean": float(np.mean(self.used)) if self.used else 0.0}
