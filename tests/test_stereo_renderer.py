import math

import cv2
import numpy as np
import pytest

from clearance_sources import load_config
from clearance_sources.fake_terrain import Terrain
from sim.stereo_renderer import StereoRenderer, StereoRig, raycast

CFG = load_config("10cm")
RIG = StereoRig.from_config(CFG)


def test_rig_matches_config():
    assert (RIG.width, RIG.height, RIG.baseline_m, RIG.tilt_deg) == (1280, 800, 0.060, 60.0)
    assert RIG.fx == pytest.approx(640 / math.tan(math.radians(37.5)))
    R = RIG.rotation()
    assert np.allclose(R.T @ R, np.eye(3))
    assert R[:, 2] @ np.array([0, 0, -1]) == pytest.approx(math.sin(math.radians(60)))   # 60 deg down


@pytest.mark.parametrize("gear_h", [0.10, 0.20])
def test_centre_depth_flat(gear_h):
    out = StereoRenderer(RIG, scale=0.25, noise_std=0).render(Terrain.named("flat"), 0.0, gear_h)
    h_cam = gear_h + 0.12
    # CHAT_SUMMARY: viewing distance at the centre 25 cm (10 cm mode), 37 cm (20 cm mode)
    assert out["depth_left"][100, 160] == pytest.approx(h_cam / math.sin(math.radians(60)), rel=0.01)


def test_hits_box_top_and_face():
    t = Terrain.named("box15")
    o = np.array([0.6, 0.0, 0.35])
    d = np.array([[1.0, 0, -0.6], [0.2, 0, -1.0]])
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    _, pts, nrm = raycast(t, o, d)
    assert pts[0, 0] == pytest.approx(1.0) and nrm[0, 0] == -1        # front face of the box
    assert pts[1, 2] == pytest.approx(0.0, abs=1e-9)                   # floor before the box
    _, pts, nrm = raycast(t, np.array([1.2, 0, 0.35]), np.array([[0.0, 0, -1.0]]))
    assert pts[0, 2] == pytest.approx(0.15) and nrm[0, 2] == 1         # box top


@pytest.mark.parametrize("texture,dots", [("cardboard", True), ("printed", False)])
def test_sgbm_recovers_ground_truth_disparity(texture, dots):
    """Rendered pairs are geometrically consistent: SGBM at the 320 px working width
    reproduces the ground-truth disparity (sub-pixel, median). Plain cardboard without dots
    is deliberately hard (median error ~0.9 px with outliers) and is measured in B7, not here."""
    r = StereoRenderer(RIG, texture=texture, ir_dots=dots, scale=0.25, seed=3)
    out = r.render(Terrain.named("box10"), 0.75, 0.10)
    sgbm = cv2.StereoSGBM_create(minDisparity=0, numDisparities=64, blockSize=5, P1=8 * 25, P2=32 * 25,
                                 uniquenessRatio=5, mode=cv2.STEREO_SGBM_MODE_HH)
    disp = sgbm.compute(out["left"], out["right"]).astype(np.float32) / 16
    gt = out["disparity_left"]
    valid = (disp > 0) & (gt < 63)
    valid[:, :70] = False                                             # left border has no match
    err = np.abs(disp - gt)[valid]
    assert valid.mean() > 0.5
    assert np.median(err) < 0.5, np.median(err)


def test_dots_add_texture():
    flat = Terrain.named("flat")
    a = StereoRenderer(RIG, ir_dots=False, scale=0.25, noise_std=0).render(flat, 0, 0.1)["left"].astype(float)
    b = StereoRenderer(RIG, ir_dots=True, scale=0.25, noise_std=0).render(flat, 0, 0.1)["left"].astype(float)
    hf = lambda im: np.abs(np.diff(im, axis=1)).mean()
    assert hf(b) > 2 * hf(a)


def test_pitch_moves_view():
    r = StereoRenderer(RIG, scale=0.25, noise_std=0)
    level = r.render(Terrain.named("flat"), 0, 0.1)["depth_left"][100, 160]
    nose_up = r.render(Terrain.named("flat"), 0, 0.1, pitch=math.radians(10))["depth_left"][100, 160]
    assert nose_up > level                                            # looks further ahead


def test_generate_sequence(tmp_path):
    import json

    from sim.stereo_renderer import generate
    m = generate(tmp_path, mode="20cm", terrain="box10", x_start=0.6, x_end=1.2, step_m=0.2, scale=0.25)
    gt = json.loads((tmp_path / "ground_truth.json").read_text())
    assert len(gt["frames"]) == 4 and (tmp_path / "0003_right.png").exists()
    assert all(abs(f["clearance_m"] - 0.20) < 1e-9 for f in gt["frames"])   # drone holds the setpoint
    assert gt["frames"][1]["step_ahead_m"] == pytest.approx(0.10)            # box in view from x=0.8


def test_feature_texture_overrides_default():
    """A piece with its own texture is rendered with that contrast instead of the renderer default."""
    from clearance_sources.fake_terrain import Feature
    r = StereoRenderer(RIG, texture="none", ir_dots=False, scale=0.25, noise_std=0, blur_px=0)
    hf = lambda tex: np.abs(np.diff(r.render(Terrain([Feature(0.15, 1.5, 0.05, 0.05, "box", tex)]), 0.0, 0.10)
                                    ["left"].astype(float), axis=1)).mean()
    assert hf("printed") > 5 * hf(None)
