import math

import numpy as np
import pytest

from clearance_sources import load_config
from clearance_sources.fake_terrain import FakeTerrainSource, Terrain
from perception.depth import DepthEstimator
from perception.terrain import TerrainMap, fit_planes, height_profile
from sim.stereo_renderer import StereoRenderer, StereoRig


def test_fit_planes_floor_and_box_top():
    rng = np.random.default_rng(0)
    floor = np.column_stack([rng.uniform(0.1, 0.3, 2000), rng.uniform(-0.1, 0.1, 2000), -0.20 + rng.normal(0, 0.001, 2000)])
    top = np.column_stack([rng.uniform(0.3, 0.5, 1000), rng.uniform(-0.1, 0.1, 1000), -0.10 + rng.normal(0, 0.001, 1000)])
    junk = rng.uniform(-0.5, 0.5, (100, 3))
    planes = fit_planes(np.vstack([floor, top, junk]), tol=0.005)
    assert len(planes) >= 2
    heights = sorted(-p.d / p.normal[2] for p in planes[:2])
    assert heights == pytest.approx([-0.20, -0.10], abs=0.002)
    assert all(p.slope_rad < math.radians(2) for p in planes[:2])


def test_profile_takes_high_percentile():
    pts = np.array([[0.105, 0, z] for z in np.linspace(-0.2, -0.1, 50)])      # a vertical face in one bin
    x, z, n = height_profile(pts, 0.1)
    assert z[0] == pytest.approx(-0.105, abs=0.002) and n[0] == 50


def fly(mode, terrain, x0, x1, dots=True, dx=0.01):
    """Stop-climb-go-like trajectory: climb in place before up-steps, descend after drops."""
    cfg = load_config(mode)
    src = FakeTerrainSource(cfg, terrain=terrain, noise_m=0, latency_s=0, clock=lambda: 0.0)
    r = StereoRenderer(StereoRig.from_config(cfg), scale=0.25, ir_dots=dots, seed=4)
    de, tm = DepthEstimator(cfg), TerrainMap(cfg)
    sp, half = cfg["setpoint_m"], src.half
    g = sp
    x = x0
    errs = []
    while x < x1:
        need = sp + max(src.terrain.max_under(x, half), src.terrain.max_under(x + 0.06, half))
        if g < need - 1e-6:
            g = min(need, g + 0.01)                   # climb in place
        else:
            g = max(need, g - 0.008)
            x += dx
        o = r.render(src.terrain, x, g)
        est = tm.update(de.compute(o["left"], o["right"]).points_level, x, -g)
        errs.append(est.clearance_m - src.truth((x, 0, -g)))
    return np.array(errs), est


@pytest.mark.parametrize("mode,terrain", [("10cm", "box10"), ("20cm", "box20"), ("10cm", "narrow"), ("10cm", "ramp25")])
def test_clearance_accuracy_and_never_optimistic(mode, terrain):
    e, _ = fly(mode, terrain, 0.4, 1.9)
    assert e.max() < 0.01, f"overestimate {e.max():.3f} m"           # (almost) never more room than there is
    assert np.percentile(np.abs(e), 90) < 0.015, np.percentile(np.abs(e), 90)


def test_flat_without_dots():
    e, _ = fly("20cm", "flat", 0.0, 0.6, dots=False)
    assert np.abs(e).max() < 0.012 and abs(np.mean(e)) < 0.006


def test_step_ahead_flag():
    cfg = load_config("20cm")
    r = StereoRenderer(StereoRig.from_config(cfg), scale=0.25, seed=4)
    de, tm = DepthEstimator(cfg), TerrainMap(cfg)
    t = Terrain.named("box15")
    seen = []
    for x in np.arange(0.40, 0.80, 0.02):
        o = r.render(t, x, 0.20)
        est = tm.update(de.compute(o["left"], o["right"]).points_level, x, -0.20)
        seen.append((x, est.step_ahead_m, est.step_distance_m))
    first = next(s for s in seen if s[1] > 0)
    assert first[0] < 0.5 and first[2] == pytest.approx(1.0 - first[0], abs=0.02)   # seen ~0.5 m ahead
    # From far away only the lower part of the front face is in view (the top is above the
    # field of view): the step height is a lower bound that grows to the full height near the box.
    assert est.step_ahead_m == pytest.approx(0.15, abs=0.015)
    assert est.step_distance_m == pytest.approx(1.0 - x, abs=0.02)
