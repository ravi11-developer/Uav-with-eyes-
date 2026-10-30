"""B2 on synthetic checkerboards: a known 'true' stereo rig with lens distortion and a small
misalignment renders board images (exact inverse mapping); calibration must recover it."""
import math

import cv2
import numpy as np
import pytest

from perception.calibration import PATTERN, SQUARE_M, calibrate, rectify_maps

W, H = 640, 400                      # half resolution keeps the test fast; same geometry otherwise
F = (W / 2) / math.tan(math.radians(37.5))
K = np.array([[F, 0, W / 2 + 3], [0, F, H / 2 - 2], [0, 0, 1]])
D = np.array([-0.12, 0.03, 0.0005, -0.0003, 0.0])
R_LR = cv2.Rodrigues(np.radians([0.4, -0.3, 0.25]))[0]       # right camera slightly rotated
T_LR = np.array([-0.060, 0.0008, 0.0004])                      # 60 mm baseline


def render_board(K, D, R_cb, t_cb, ss=3):
    """Image of the checkerboard (plane z=0 in board frame, pose R_cb,t_cb in camera frame),
    supersampled ss x ss per pixel (anti-aliased edges, like a real lens + sensor)."""
    o = (np.arange(ss) + 0.5) / ss - 0.5
    u, v = np.meshgrid((np.arange(W)[:, None] + o).ravel().astype(np.float32),
                       (np.arange(H)[:, None] + o).ravel().astype(np.float32))
    pts = np.stack([u.ravel(), v.ravel()], -1).reshape(-1, 1, 2)
    rays = cv2.undistortPoints(pts, K, D).reshape(-1, 2)
    d = np.column_stack([rays, np.ones(len(rays))])            # camera-frame ray directions
    n = R_cb[:, 2]                                              # board normal in camera frame
    s = (n @ t_cb) / (d @ n)
    P = d * s[:, None] - t_cb                                   # point on board, camera frame minus origin
    B = P @ R_cb                                                # board coordinates
    i = np.floor(B[:, 0] / SQUARE_M + 1).astype(int)
    j = np.floor(B[:, 1] / SQUARE_M + 1).astype(int)
    inside = (i >= 0) & (i <= PATTERN[0]) & (j >= 0) & (j <= PATTERN[1]) & (s > 0)
    img = np.full(len(s), 200.0)
    img[inside] = np.where((i[inside] + j[inside]) % 2 == 0, 30.0, 225.0)
    img = img.reshape(H * ss, W * ss).reshape(H, ss, W, ss).mean(axis=(1, 3)).astype(np.float32)
    img = cv2.GaussianBlur(img, (3, 3), 0.5)
    return np.clip(img + np.random.default_rng(len(s)).normal(0, 1.5, img.shape), 0, 255).astype(np.uint8)


def views(n=16, seed=0):
    rng = np.random.default_rng(seed)
    pairs = []
    centre = np.array([(PATTERN[0] - 1) * SQUARE_M / 2, (PATTERN[1] - 1) * SQUARE_M / 2, 0])
    for _ in range(n):
        R_cb = cv2.Rodrigues(np.radians(rng.uniform([-30, -30, -15], [30, 30, 15])))[0]
        pos = np.array([rng.uniform(-0.06, 0.06), rng.uniform(-0.04, 0.04), rng.uniform(0.28, 0.45)])
        t_cb = pos - R_cb @ centre
        left = render_board(K, D, R_cb, t_cb)
        right = render_board(K, D, R_LR @ R_cb, R_LR @ t_cb + T_LR)
        pairs.append((left, right))
    return pairs


@pytest.fixture(scope="module")
def calib():
    return calibrate(views(), (W, H))


def test_recovers_rig(calib):
    assert calib["n_pairs"] >= 12
    assert calib["rms_px"] < 0.15
    assert calib["baseline_m"] == pytest.approx(0.060, abs=0.001)
    K1 = np.array(calib["K1"])
    assert K1[0, 0] == pytest.approx(F, rel=0.01)
    assert np.array(calib["D1"]).ravel()[0] == pytest.approx(-0.12, abs=0.02)


def test_rectified_rows_aligned(calib):
    """PLAN done-criterion: rectified row error < 0.5 px."""
    assert calib["row_error_mean_px"] < 0.1
    assert calib["row_error_max_px"] < 0.5


def test_rectify_maps_shape(calib):
    (m1x, m1y), (m2x, m2y) = rectify_maps(calib)
    assert m1x.shape == (H, W) and m2y.shape == (H, W)
