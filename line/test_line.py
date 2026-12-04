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


def heading(cfg, pose_ned):
    """The same pose with the drone turned so the CAMERA looks along +x (mount_yaw_deg 180: drone faces -x)."""
    yaw0 = math.radians(cfg["drone"]["mono_camera"].get("mount_yaw_deg", 0.0))
    return (*pose_ned[:5], pose_ned[5] + yaw0)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def solve(cfg, mmap, sim, pose_ned):
    cam = cfg["drone"]["mono_camera"]
    pose_ned = heading(cfg, pose_ned)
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
    yaw_ned = heading(cfg, pose)[5]                                       # the Pixhawk's heading, not the camera's
    assert abs(math.degrees(wrap(yaw_of(est.R) + yaw_ned))) < 0.5       # FLU yaw (+ left) = -NED yaw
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


def test_tail_camera_reports_the_pixhawk_heading(setup):
    """Camera at the tail (mount_yaw_deg 180): the pose sent to the Pixhawk must carry the PIXHAWK's heading
    (drone facing -x, yaw 180), and roll/pitch must follow the drone, not come out mirrored."""
    cfg, mmap, sim = setup
    if cfg["drone"]["mono_camera"].get("mount_yaw_deg", 0.0) != 180.0:
        pytest.skip("camera not at the tail in config/drone.yaml")
    est = solve(cfg, mmap, sim, (0.5, 0.0, -0.15, 0.06, 0.04, 0.0))     # right side down 3.4 deg, nose up 2.3 deg
    assert est is not None
    assert abs(abs(math.degrees(yaw_of(est.R))) - 180.0) < 0.5
    r, p = roll_pitch_of(est.R)
    assert abs(math.degrees(r) - math.degrees(0.06)) < 0.5 and abs(math.degrees(p) - math.degrees(0.04)) < 0.5


def test_line_out_and_back_plan():
    """--line ... --back: hold, out along +x, hold, back to the start, hold; smooth (zero speed at every stop)."""
    from line_nav import plan_line
    start = np.array([-0.05, 0.004, 0.20])
    legs = plan_line(start, 0.45, 0.05, 3.0, back=True)
    names = [L.name for L in legs]
    assert names == ["hold start", "line", "hold end", "back", "hold home"]
    out, back = legs[1], legs[3]
    assert np.allclose(out.p0, [-0.05, 0.0, 0.20]) and np.allclose(out.p1, [0.40, 0.0, 0.20])
    assert np.allclose(back.p0, out.p1) and np.allclose(back.p1, out.p0)
    for L in (out, back):
        for t in (0.0, L.T):
            assert np.linalg.norm(L.at(t)[1]) < 1e-9                    # starts and stops at rest
        speeds = [np.linalg.norm(L.at(t)[1]) for t in np.linspace(0, L.T, 200)]
        assert max(speeds) <= 0.05 + 1e-6                                # never faster than --speed
        assert np.allclose([L.at(t)[0][2] for t in np.linspace(0, L.T, 20)], 0.20)   # height held
    assert [L.name for L in plan_line(start, 0.45, 0.05, 3.0)] == ["hold start", "line", "hold end"]


# ---------------------------------------------------------------- terrain following
TERRAIN_MAP = HERE / "markers_terrain.yaml"
FOOT, MARGIN, CLR = 0.12, 0.05, 0.15


def test_flat_map_has_no_terrain():
    """The old line maps have no terrain: list -> the height is just --height above the floor everywhere."""
    from terrain import Terrain
    t = Terrain.load(HERE / "markers_box.yaml")
    assert t.flat
    prof = t.profile(0.20, FOOT + MARGIN, 1.0)
    assert all(abs(prof(x) - 0.20) < 1e-9 for x in np.linspace(-1, 2, 50))


def test_terrain_profile_keeps_the_clearance():
    """Never closer than the clearance to anything under the footprint, exactly the clearance over a surface
    longer than the footprint, and never steeper than climb rate / speed."""
    from terrain import Terrain
    t = Terrain.load(TERRAIN_MAP)
    slope = 0.05 / 0.04                                      # 5 cm/s climb at 4 cm/s
    prof = t.profile(CLR, FOOT + MARGIN, slope)
    xs = np.arange(-0.2, 1.8, 0.005)
    z = np.array([prof(x) for x in xs])
    under = np.array([t.under(x, FOOT + MARGIN) for x in xs])
    assert np.all(z >= under + CLR - 1e-9)
    assert np.max(np.abs(np.diff(z)) / 0.005) <= slope + 1e-6
    assert abs(prof(0.0) - (0.06 + CLR)) < 1e-9              # start platform 6 cm
    assert abs(prof(0.30) - (0.06 + CLR)) < 1e-9             # long box: 6 + 15
    assert abs(prof(1.50) - (0.32 + CLR)) < 1e-9             # tall box: 32 + 15
    # the climb to the middle box (25 cm) is finished before the frame + margin reaches its edge (x 1.006)
    assert abs(prof(1.006 - FOOT - MARGIN) - (0.25 + CLR)) < 1e-9


def test_terrain_null_height_refuses_to_load(tmp_path):
    from terrain import Terrain
    f = tmp_path / "m.yaml"
    f.write_text("markers: []\nterrain:\n  - [0.0, 0.5, null]\n")
    with pytest.raises(TypeError):
        Terrain.load(f)


def test_leg_follows_the_terrain():
    """A leg along x with the profile: height from the profile at the commanded x, vertical speed = slope * vx."""
    from line_nav import move
    from terrain import Terrain
    t = Terrain.load(TERRAIN_MAP)
    prof = t.profile(CLR, FOOT + MARGIN, 1.25)
    L = move("line", [0.0, 0.0, 0.21], [1.15, 0.0, 0.21], 0.04)
    L.zf = prof
    for tt in np.linspace(0, L.T, 300):
        p, v = L.at(tt)
        assert abs(p[2] - prof(p[0])) < 1e-9
        assert abs(v[2] - prof.slope_at(p[0]) * v[0]) < 1e-9
        assert abs(v[2]) <= 0.05 + 1e-3                    # climb rate limit (5 cm/s)


def test_pose_over_terrain(setup):
    """Markers on surfaces of different heights (map z): the drone's height above the FLOOR is still right."""
    cfg, _, _ = setup
    mmap = load_map(TERRAIN_MAP)
    tiles = [MarkerTile(m.id, m.x, m.y, m.z, 0.0) for m in mmap.values()]
    sim = SimMarkerCamera(cfg, "flat", markers=tiles, latency_s=0.0, pixel_noise_px=0.0, miss_rate=0.0)
    cam, ar = cfg["drone"]["mono_camera"], cfg["drone"]["aruco"]
    solver = PoseSolver(cam, mmap)
    yaw = math.radians(cam.get("mount_yaw_deg", 0.0))
    for x, z in ((0.0, 0.06), (0.0, 0.21), (0.70, 0.27), (0.90, 0.40), (1.10, 0.40)):
        obs = sim.project((x, 0.0, -z, 0.0, 0.0, yaw), noise=False)
        mps = aruco.marker_poses(obs, mono_K(cam), None, ar["marker_size_m"], mono_camera_rotation(cam, 0, 0),
                                 ar["min_side_px"], ar["max_view_angle_deg"])
        est = solver.solve(mps)
        assert est is not None and est.n >= 2, (x, z)
        assert np.linalg.norm(est.p - [x, 0.0, z]) < 0.01, (x, z, est.p)


def test_lone_marker_jump_is_dropped():
    """A pose on ONE marker that lands far from the last accepted pose (seen just before) is a bad reading."""
    from types import SimpleNamespace as NS

    from marker_feed import JUMP_M, JUMP_WINDOW_S, lone_jump
    last = (10.0, NS(p=np.array([1.07, -0.04, 0.38]), n=3))
    wild = NS(p=np.array([1.62, -0.36, 0.38]), n=1)                 # the 2026-12-04 12:35 frame
    near = NS(p=np.array([1.08, -0.04, 0.38]), n=1)
    assert lone_jump(last, wild, 10.03)                              # 33 ms later, 64 cm away: dropped
    assert not lone_jump(last, near, 10.03)                          # 1 cm away: kept
    assert not lone_jump(last, NS(p=wild.p, n=2), 10.03)             # 2 markers agree: kept
    assert not lone_jump(last, wild, 10.0 + JUMP_WINDOW_S + 0.01)    # reference too old: taken again
    assert not lone_jump(None, wild, 10.03)                          # nothing to compare with yet
    assert JUMP_M >= 0.10                                            # >> frame-to-frame motion (<= 0.5 cm)


def test_ekf_disagreement_must_last_before_landing(monkeypatch):
    """EKF and markers apart by more than EKF_DIFF_M: land only once it has lasted EKF_DIFF_FOR_S."""
    from types import SimpleNamespace as NS

    import line_nav
    from line_nav import EKF_DIFF_FOR_S, EKF_DIFF_M, Flight
    now = [100.0]
    monkeypatch.setattr(line_nav.time, "monotonic", lambda: now[0])
    p = np.array([1.0, 0.0, 0.40])
    ekf = [p.copy()]
    f = Flight.__new__(Flight)                                       # only what danger() needs
    f.feed = NS(current=lambda: (0.03, NS(p=p)))
    f.px = NS(ekf=lambda: (0.02, ekf[0]))
    f.max_height, f.end_x, f.profile = 2.0, 5.0, (lambda x: 0.40)
    f.low_since = f.diff_since = None
    assert f.danger(None) is None                                    # agree
    ekf[0] = p + [0.0, 0.0, EKF_DIFF_M + 0.05]                       # one bad jump
    assert f.danger(None) is None                                    # just started: no landing
    now[0] += EKF_DIFF_FOR_S / 2
    assert f.danger(None) is None
    ekf[0] = p.copy()                                                # closed again: timer resets
    assert f.danger(None) is None and f.diff_since is None
    ekf[0] = p + [0.0, 0.0, EKF_DIFF_M + 0.05]
    assert f.danger(None) is None
    now[0] += EKF_DIFF_FOR_S + 0.01                                  # stays apart: land
    assert "disagree" in f.danger(None)
