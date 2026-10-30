import numpy as np
import pytest

from clearance_sources import load_config
from clearance_sources.fake_terrain import Terrain
from perception.depth import DepthEstimator
from sim.stereo_renderer import StereoRenderer, StereoRig


@pytest.mark.parametrize("mode", ["10cm", "20cm"])
def test_flat_floor_depth_matches_theory(mode):
    cfg = load_config(mode)
    r = StereoRenderer(StereoRig.from_config(cfg), seed=5)
    h = cfg["setpoint_m"]
    out = r.render(Terrain.named("flat"), 0.0, h)
    de = DepthEstimator(cfg)
    res = de.compute(out["left"], out["right"])
    assert len(res.points_level) > 2000
    z = res.points_level[:, 2]                          # floor is at -h in the level frame
    err = z + h
    # One pixel of disparity at the view centre: Z^2/(fB); SGBM is sub-pixel, so expect well below it.
    Zc = (h + 0.12) / np.sin(np.radians(60))
    px = Zc ** 2 / (de.f * de.B)
    assert abs(np.median(err)) < 0.3 * px, (np.median(err), px)
    assert np.percentile(np.abs(err), 90) < 1.0 * px


def test_box_top_seen_at_right_height():
    cfg = load_config("20cm")
    r = StereoRenderer(StereoRig.from_config(cfg), seed=6)
    out = r.render(Terrain.named("box10"), 0.7, 0.20)       # box from x=1.0: 0.3 m ahead
    res = DepthEstimator(cfg).compute(out["left"], out["right"])
    p = res.points_level
    top = p[(p[:, 0] > 0.36) & (p[:, 0] < 0.5)]               # world x 1.06..1.2 -> on the box top
    floor = p[(p[:, 0] > 0.13) & (p[:, 0] < 0.25)]
    assert np.median(top[:, 2]) == pytest.approx(-0.10, abs=0.008)
    assert np.median(floor[:, 2]) == pytest.approx(-0.20, abs=0.005)


def test_attitude_levelling():
    cfg = load_config("10cm")
    r = StereoRenderer(StereoRig.from_config(cfg), seed=7)
    pitch = np.radians(5)
    out = r.render(Terrain.named("flat"), 0.0, 0.10, pitch=pitch)
    res = DepthEstimator(cfg).compute(out["left"], out["right"], pitch=pitch)
    assert np.median(res.points_level[:, 2]) == pytest.approx(-0.10, abs=0.003)
    # Ignoring the attitude tilts the floor: the median error grows well beyond the levelled one.
    bad = DepthEstimator(cfg).compute(out["left"], out["right"])
    assert abs(np.median(bad.points_level[:, 2]) + 0.10) > 0.005


def test_attitude_sign_conventions():
    """FRD attitude: +roll = right side down (body-left axis tilts up), +pitch = nose up."""
    from perception.geometry import attitude_matrix
    assert (attitude_matrix(roll=0.1) @ np.array([0, 1, 0]))[2] == pytest.approx(np.sin(0.1))
    assert (attitude_matrix(pitch=0.1) @ np.array([1, 0, 0]))[2] == pytest.approx(np.sin(0.1))


def test_roll_levelling():
    cfg = load_config("10cm")
    roll = np.radians(5)
    out = StereoRenderer(StereoRig.from_config(cfg), seed=8).render(Terrain.named("flat"), 0.0, 0.10, roll=roll)
    res = DepthEstimator(cfg).compute(out["left"], out["right"], roll=roll)
    assert np.median(res.points_level[:, 2]) == pytest.approx(-0.10, abs=0.003)
