"""ArUco clearance (single camera): geometry, marker layout, detection on rendered images, clearance vs truth,
closed loop on the Python vehicle model, and single-camera ChArUco calibration."""
import json
import math

import cv2
import numpy as np
import pytest

from clearance_sources import ClearanceSource, load_config, make_source
from clearance_sources.aruco import ArucoSource
from clearance_sources.fake_terrain import FakeTerrainSource, Terrain
from flight.position_sources import make_position_source
from perception import aruco
from perception.calibration import calibrate_mono, charuco_board
from perception.geometry import mono_camera_rotation, mono_K
from sim.marker_camera import SimMarkerCamera, _pieces, layout_markers, render_image


class Clock:
    t = 0.0

    def __call__(self):
        return self.t


def test_portrait_rotation_is_a_rotation_and_long_side_runs_along_the_course():
    cam = dict(load_config("10cm")["drone"]["mono_camera"], mount_roll_deg=0.0)   # ideal mount (no bracket twist)
    R = mono_camera_rotation(cam)
    assert np.allclose(R.T @ R, np.eye(3), atol=1e-9) and np.isclose(np.linalg.det(R), 1.0)
    assert abs(R[0, 0]) > 0.5 and abs(R[1, 0]) < 1e-9       # sensor u axis lies in the x-z plane (along the course)
    assert R[2, 2] < 0 and np.isclose(math.degrees(math.asin(-R[2, 2])), cam["tilt_deg"])


@pytest.mark.parametrize("course", ["course", "landscape"])
def test_layout_covers_every_surface_without_crossing_edges(course):
    cfg = load_config("10cm")
    ar = cfg["drone"]["aruco"]
    terr = Terrain.named(course)
    mk = layout_markers(terr, pitch=ar["pitch_m"], tile=ar["tile_size_m"])
    assert len({m.id for m in mk}) == len(mk)
    for x0, x1, h0, h1 in _pieces(terr, -0.3, 7.0):
        on = [m for m in mk if x0 <= m.x <= x1]
        L = ar["tile_size_m"] * math.cos(math.atan2(h1 - h0, x1 - x0))
        if x1 - x0 < L:
            assert not on
            continue
        assert on, (x0, x1)
        xs = sorted(m.x for m in on)
        assert xs[0] - L / 2 >= x0 - 1e-6 and xs[-1] + L / 2 <= x1 + 1e-6          # never across an edge
        if len(xs) > 1:
            gaps = np.diff(xs)
            assert gaps.min() >= L - 1e-6 and gaps.max() < 2 * L          # no overlap, no gap that fits another tile
            assert xs[0] - L / 2 - x0 < 0.002 and x1 - xs[-1] - L / 2 < 0.002     # flush with both edges
        for m in on:
            assert abs(m.z - terr.height(m.x)) < 1e-6


def test_detection_on_a_rendered_image_matches_the_geometry():
    """Image path (what the Pi does): rendered tiles -> OpenCV detector -> pose -> plane distance."""
    cfg = load_config("10cm")
    cam = SimMarkerCamera(cfg, "flat", latency_s=0.0, pixel_noise_px=0.0, miss_rate=0.0)
    pose = (0.3, 0.0, -0.10, 0.0, 0.0, 0.0)                      # 10 cm clearance over the floor
    img = render_image(cam, pose)
    det = aruco.detect(img, aruco.make_detector(cfg["drone"]["aruco"]["dictionary"]))
    proj = dict(cam.project(pose, noise=False))
    assert len(det) >= 5
    R_lc = mono_camera_rotation(cfg["drone"]["mono_camera"])
    poses = aruco.marker_poses(det, mono_K(cfg["drone"]["mono_camera"]), None,
                               cfg["drone"]["aruco"]["marker_size_m"], R_lc)
    assert len(poses) >= 5
    _, C = cam.camera_pose(pose)
    for p in poses:
        if p.id in proj:
            assert np.abs(p.corners - proj[p.id]).max() < 1.0            # detector agrees with the projection
        # camera height above the floor plane: mm-level for near (large) markers, ~1 cm for far small ones
        assert abs(p.plane_distance() - C[2]) < (0.007 if p.side_px > 40 else 0.012)
        assert (R_lc @ p.normal_cam)[2] > 0.95                           # upward-facing solution chosen
    assert np.median([abs(p.plane_distance() - C[2]) for p in poses]) < 0.005


def test_sim_camera_hides_markers_behind_a_box_face():
    cfg = load_config("10cm")
    cam = SimMarkerCamera(cfg, "box20", latency_s=0.0, pixel_noise_px=0.0, miss_rate=0.0)
    seen = {i for i, _ in cam.project((0.75, 0.0, -0.10, 0, 0, 0), noise=False)}
    behind = {m.id for m in cam.markers if m.z == 0.0 and m.x > 1.5}
    assert seen and not (seen & behind)


def test_make_source_aruco():
    cfg = load_config("20cm")
    cfg["clearance_source"] = "aruco"
    src = make_source(cfg, terrain="flat")
    assert isinstance(src, ArucoSource) and isinstance(src, ClearanceSource)


@pytest.mark.parametrize("mode", ["20cm", "10cm"])
def test_clearance_matches_truth_on_a_smooth_pass(mode):
    """Constant height over the course (every box passes underneath): median error mm-level, never more than
    2 cm optimistic (box edges are padded conservatively, like the stereo map)."""
    cfg = load_config(mode)
    clk = Clock()
    src = ArucoSource(cfg, clock=clk, terrain="course", latency_s=0.0, seed=3)
    truth = FakeTerrainSource(cfg, terrain="course", clock=clk)
    errs, x = [], 0.0
    while x < 6.0:
        pos = (x, 0.0, -0.35)
        e = src.update((0.0, 0.0, 0.0), pos)
        assert e.valid
        errs.append(e.clearance_m - truth.truth(pos))
        clk.t += 0.05
        x = round(x + 0.01, 4)
    errs = np.array(errs)
    # 6 mm: the B0224's 110 deg lens makes markers ~1.5x smaller than the 75 deg lens this was first tuned for
    # (4 mm then); ~5 mm at the 960 px working width (config/drone.yaml)
    assert np.median(np.abs(errs)) < 0.006
    assert errs.max() < 0.02


def test_step_is_seen_before_the_drone_reaches_the_box():
    cfg = load_config("10cm")
    clk = Clock()
    src = ArucoSource(cfg, clock=clk, terrain="box15", latency_s=0.0, seed=2)
    half = cfg["drone"]["footprint_half_length_m"]
    first = None
    for k in range(100):                                    # 10 cm clearance over the floor, towards x = 1.0
        x = k * 0.01
        e = src.update((0.0, 0.0, 0.0), (x, 0.0, -0.10))
        clk.t += 0.05
        if e.valid and e.step_ahead_m > 0.12 and first is None:
            first = x
    assert first is not None and 1.0 - (first + half) > 0.15     # >= 15 cm warning before the front reaches it


@pytest.mark.parametrize("mode,terrain", [("20cm", "course"), ("10cm", "landscape")])
def test_closed_loop_python_model(mode, terrain, capsys):
    from sitl.run_aruco import main
    rc = main(["--mode", mode, "--terrain", terrain, "--sim", "--seed", "2"])
    s = json.loads(next(line for line in capsys.readouterr().out.splitlines() if line.startswith("SUMMARY "))[8:])
    assert rc == 0 and s["result"] == "DONE"
    assert s["min_true_clearance_m"] > s["floor_m"]
    assert s["vision_max_optimistic_m"] < 0.03


def test_position_source_registry():
    cfg = load_config("10cm")
    assert make_position_source("gps", cfg, None) is None
    with pytest.raises(ValueError):
        make_position_source("sonar", cfg, None)


def test_mono_calibration_recovers_the_focal_length():
    """Synthetic views of the printed ChArUco board through a known pinhole camera."""
    rng = np.random.default_rng(0)
    board = charuco_board()
    ppm = 4000.0                                             # board image pixels per metre
    from perception.calibration import CHARUCO
    (nc, nr), sq = CHARUCO["squares"], CHARUCO["square_m"]
    bw, bh = int(nc * sq * ppm), int(nr * sq * ppm)
    bimg = board.generateImage((bw, bh), marginSize=0)
    W, H, f = 1280, 800, 820.0
    K = np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1.0]])
    S = np.array([[1 / ppm, 0, -bw / ppm / 2], [0, 1 / ppm, -bh / ppm / 2], [0, 0, 1.0]])
    views = []
    for _ in range(14):
        rv = rng.uniform(-0.45, 0.45, 3)
        rv[2] = rng.uniform(-0.3, 0.3)
        R, _ = cv2.Rodrigues(rv)
        t = np.array([rng.uniform(-0.08, 0.08), rng.uniform(-0.05, 0.05), rng.uniform(0.35, 0.6)])
        Hm = K @ np.column_stack([R[:, 0], R[:, 1], t]) @ S
        img = cv2.warpPerspective(bimg, Hm, (W, H), borderValue=170)
        img = cv2.GaussianBlur(img, (0, 0), 0.6)
        views.append(np.clip(img + rng.normal(0, 2, img.shape), 0, 255).astype(np.uint8))
    c = calibrate_mono(views)
    assert c["rms_px"] < 0.5
    assert abs(c["K"][0][0] - f) / f < 0.01 and abs(c["K"][1][1] - f) / f < 0.01


def test_calibration_refuses_the_other_rotate_180_setting(tmp_path):
    from perception.calibration import load_mono_calib, save
    cfg = load_config("10cm")
    cam = cfg["drone"]["mono_camera"]
    calib = {"image_size": [cam["sensor_width"], cam["sensor_height"]], "rms_px": 0.3, "n_views": 20,
             "K": [[450.0, 0, 640.0], [0, 450.0, 400.0], [0, 0, 1.0]], "D": [0.0] * 8}
    p = tmp_path / "mono_calib.yaml"
    for flip in (False, True):
        save({**calib, "rotate_180": flip}, p)
        cam["rotate_180"] = flip
        K, _ = load_mono_calib(cfg, p)                       # same setting: loads, scaled to the working width
        assert np.isclose(K[0, 2], 640.0 * cam["working_width"] / cam["sensor_width"])
        cam["rotate_180"] = not flip
        with pytest.raises(ValueError, match="rotate_180"):
            load_mono_calib(cfg, p)
