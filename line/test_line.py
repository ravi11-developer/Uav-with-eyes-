"""Checks of the line-demo maths:  .venv/bin/python -m pytest line -q"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))

from clearance_sources.base import load_config  # noqa: E402
from perception import aruco  # noqa: E402
from perception.geometry import mono_camera_rotation, mono_K  # noqa: E402
from sim.marker_camera import MarkerTile, SimMarkerCamera  # noqa: E402

from marker_pose import MAP_PATH, PoseSolver, load_map, roll_pitch_of, yaw_of  # noqa: E402


@pytest.fixture(scope="module")
def setup():
    cfg = load_config()
    mmap = load_map(MAP_PATH)
    tiles = [MarkerTile(m.id, m.x, m.y, m.z, 0.0) for m in mmap.values()]
    sim = SimMarkerCamera(cfg, "flat", markers=tiles, latency_s=0.0, pixel_noise_px=0.0, miss_rate=0.0)
    return cfg, mmap, sim


def solve(cfg, mmap, sim, pose_ned):
    cam = cfg["drone"]["mono_camera"]
    obs = sim.project(pose_ned, noise=False)
    R_level = mono_camera_rotation(cam, pose_ned[3], pose_ned[4])
    mps = aruco.marker_poses(obs, mono_K(cam), None, cfg["drone"]["aruco"]["marker_size_m"], R_level,
                             cfg["drone"]["aruco"]["min_side_px"], cfg["drone"]["aruco"]["max_view_angle_deg"])
    return PoseSolver(cam, mmap).solve(mps)


@pytest.mark.parametrize("pose", [
    (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),             # on the start mark, on the floor
    (0.5, 0.0, -0.15, 0.0, 0.0, 0.0),           # 15 cm up, on the line
    (1.2, 0.06, -0.15, 0.0, 0.0, 0.0),          # 6 cm right of the line
    (1.0, -0.08, -0.25, 0.0, 0.0, 0.0),         # 8 cm left, 25 cm up
    (0.8, 0.02, -0.15, 0.05, -0.04, 0.10),      # tilted and turned
    (2.0, 0.0, -0.15, -0.06, 0.06, -0.15),
])
def test_pose_from_markers(setup, pose):
    cfg, mmap, sim = setup
    est = solve(cfg, mmap, sim, pose)
    assert est is not None and est.n >= 2
    x, y_right, z_down, roll, pitch, yaw_ned = pose
    assert np.allclose(est.p, [x, -y_right, -z_down], atol=0.003), est.p
    assert abs(math.degrees(yaw_of(est.R) + yaw_ned)) < 0.5             # FLU yaw (+ left) = -NED yaw
    r, p = roll_pitch_of(est.R)
    assert abs(math.degrees(r - roll)) < 0.5 and abs(math.degrees(p - pitch)) < 0.5


def test_map_default():
    mmap = load_map(MAP_PATH)
    assert len(mmap) == 40 and mmap[0].x == pytest.approx(0.10) and mmap[39].x == pytest.approx(4.0)


def test_unknown_marker_ignored(setup):
    cfg, mmap, sim = setup
    small = {k: v for k, v in mmap.items() if k >= 5}
    est = solve(cfg, small, sim, (0.3, 0.0, -0.15, 0.0, 0.0, 0.0))
    assert est is not None and all(i >= 5 for i in est.ids)
