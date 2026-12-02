"""Drone pose from the ArUco markers on the line (no mocap, no GPS, no optical flow).

Course frame (everything in line/): x along the line (the printed arrows), y to the LEFT, z UP, metres.
Origin: the start mark on the floor (the drone's centre sits on it before take-off). Floor = z 0.
The drone's reference point is the BOTTOM OF THE LANDING GEAR below the drone's centre, so its z is the clearance
above a flat floor.

Each marker of known size gives the camera's full pose relative to that marker (perception.aruco). With the
marker's tape-measured spot on the course (line/markers_line.yaml) and the camera mount (config/drone.yaml
mono_camera: tilt, portrait, height above the gear, offset ahead), that gives the drone's x, y, z, roll, pitch, yaw.
Every visible marker gives one answer; the median of the ones that agree is used.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

from perception.geometry import mono_camera_offset, mono_camera_rotation

HERE = Path(__file__).resolve().parent
MAP_PATH = HERE / "markers_line.yaml"

# Marker frame (perception/aruco.py): x = right of the print, y = the arrow, z = out of the paper.
# Glued flat with the arrow along the line: marker x -> course -y, marker y -> course +x, marker z -> up.
R_COURSE_MARKER = np.array([[0.0, 1.0, 0.0],
                            [-1.0, 0.0, 0.0],
                            [0.0, 0.0, 1.0]])


@dataclass
class Marker:
    id: int
    x: float
    y: float
    z: float = 0.0


def load_map(path: Path | str = MAP_PATH) -> dict[int, Marker]:
    d = yaml.safe_load(Path(path).read_text())
    out = {}
    for m in d["markers"]:
        mk = Marker(int(m["id"]), float(m["x"]), float(m.get("y", 0.0)), float(m.get("z", 0.0)))
        if mk.id in out:
            raise ValueError(f"marker id {mk.id} appears twice in {path}")
        out[mk.id] = mk
    return out


def yaw_of(R: np.ndarray) -> float:
    """Heading of a z-up body rotation (FLU): angle of the body's +x from course +x, + to the left, rad."""
    return math.atan2(R[1, 0], R[0, 0])


def roll_pitch_of(R: np.ndarray) -> tuple[float, float]:
    """FLU body rotation -> (roll, pitch) in ArduPilot's sense (roll + right side down, pitch + nose up), rad."""
    # ZYX Euler of the NED/FRD version: R_ned = F R F, F = diag(1, -1, -1)
    F = np.diag([1.0, -1.0, -1.0])
    Rn = F @ R @ F
    pitch = -math.asin(max(-1.0, min(1.0, Rn[2, 0])))
    roll = math.atan2(Rn[2, 1], Rn[2, 2])
    return roll, pitch


@dataclass
class Pose:
    p: np.ndarray            # gear-bottom point, course frame (m)
    R: np.ndarray            # body (FLU) -> course rotation
    n: int                   # markers that agreed
    n_seen: int              # markers detected with a usable pose
    ids: list

    @property
    def yaw(self) -> float:
        return yaw_of(self.R)


class PoseSolver:
    def __init__(self, cam_cfg: dict, marker_map: dict[int, Marker], outlier_m: float = 0.05):
        self.map = marker_map
        self.outlier = outlier_m
        self.R_body_cam = mono_camera_rotation(cam_cfg, 0.0, 0.0)   # camera axes in the body (FLU) frame
        self.off_body = mono_camera_offset(cam_cfg, 0.0, 0.0)       # optical centre from the gear-bottom point

    def from_marker(self, mp) -> tuple[np.ndarray, np.ndarray] | None:
        """(gear-bottom point, body->course rotation) from one perception.aruco.MarkerPose."""
        m = self.map.get(mp.id)
        if m is None:
            return None
        R_course_cam = R_COURSE_MARKER @ mp.R.T
        cam = np.array([m.x, m.y, m.z]) + R_COURSE_MARKER @ (-mp.R.T @ mp.t)
        R_course_body = R_course_cam @ self.R_body_cam.T
        return cam - R_course_body @ self.off_body, R_course_body

    def solve(self, marker_poses) -> Pose | None:
        sols = [(mp.id, s) for mp in marker_poses if (s := self.from_marker(mp)) is not None]
        if not sols:
            return None
        P = np.array([s[0] for _, s in sols])
        med = np.median(P, axis=0)
        keep = np.linalg.norm(P - med, axis=1) < self.outlier
        if not keep.any():
            return None
        Rs = [s[1] for (_, s), k in zip(sols, keep) if k]
        # Average rotation: mean of the matrices, projected back onto a rotation (SVD).
        U, _, Vt = np.linalg.svd(np.mean(Rs, axis=0))
        R = U @ np.diag([1.0, 1.0, np.linalg.det(U @ Vt)]) @ Vt
        return Pose(np.median(P[keep], axis=0), R, int(keep.sum()), len(sols),
                    [i for (i, _), k in zip(sols, keep) if k])
