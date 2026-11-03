import math

import pytest

from clearance_sources import ClearanceSource, load_config, make_source
from clearance_sources.fake_terrain import FakeTerrainSource, Terrain, lookahead_m


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def src(mode="20cm", **kw):
    clock = Clock()
    kw.setdefault("noise_m", 0.0)
    kw.setdefault("latency_s", 0.0)
    return FakeTerrainSource(load_config(mode), clock=clock, **kw), clock


def test_is_clearance_source():
    s, _ = src()
    assert isinstance(s, ClearanceSource)
    assert isinstance(make_source(load_config("20cm")), FakeTerrainSource)


@pytest.mark.parametrize("h", [0.05, 0.10, 0.15, 0.20])
def test_box_heights(h):
    s, _ = src(terrain=f"box{int(h * 100):02d}")
    e = s.update((0, 0, 0), (1.25, 0, -0.40))
    assert e.valid and e.clearance_m == pytest.approx(0.40 - h, abs=1e-9)


def test_flat_and_footprint_edge():
    s, _ = src(terrain="box10")
    assert s.update((0, 0, 0), (0.5, 0, -0.2)).clearance_m == pytest.approx(0.2)
    # Box starts at x=1.0; footprint half 0.12 -> the box is under the gear from x=0.88.
    assert s.update((0, 0, 0), (0.89, 0, -0.3)).clearance_m == pytest.approx(0.2)
    assert s.update((0, 0, 0), (0.87, 0, -0.3)).clearance_m == pytest.approx(0.3)


def test_narrow_box_is_seen():
    s, _ = src(terrain="narrow")
    assert s.update((0, 0, 0), (1.05, 0, -0.3)).clearance_m == pytest.approx(0.2)


def test_ramp_slope():
    t = Terrain.named("ramp25")
    assert math.degrees(t.slope(1.1)) == pytest.approx(25.0, abs=0.1)
    assert t.height(1.0 + 0.5 * 0.15 / math.tan(math.radians(25))) == pytest.approx(0.075)


def test_lookahead_matches_geometry():
    # CHAT_SUMMARY: view reaches ~32 cm (10 cm mode) and ~47 cm (20 cm mode) ahead of the camera.
    assert lookahead_m(load_config("10cm")) - 0.10 == pytest.approx(0.32, abs=0.02)
    assert lookahead_m(load_config("20cm")) - 0.10 == pytest.approx(0.47, abs=0.02)


def test_step_ahead():
    s, _ = src(terrain="box15")
    e = s.update((0, 0, 0), (0.6, 0, -0.35))
    assert e.step_ahead_m == pytest.approx(0.15)
    assert e.step_distance_m == pytest.approx(0.4, abs=0.006)
    e = s.update((0, 0, 0), (1.25, 0, -0.35))   # on top: next step is the drop
    assert e.step_ahead_m == pytest.approx(-0.15)
    e = s.update((0, 0, 0), (-1.0, 0, -0.35))   # far away: nothing in view
    assert e.step_ahead_m == 0 and math.isinf(e.step_distance_m)


def test_latency_and_rate():
    s, clk = src(terrain="flat", latency_s=0.1)
    assert not s.update((0, 0, 0), (0, 0, -0.20)).valid      # nothing old enough yet
    for i in range(1, 30):
        clk.t = i * 0.05
        e = s.update((0, 0, 0), (0, 0, -(0.20 + 0.1 * clk.t)))  # climbing 0.1 m/s
    assert e.clearance_m == pytest.approx(0.20 + 0.1 * (clk.t - 0.1), abs=1e-6)
    assert e.rate_mps == pytest.approx(0.1, abs=1e-6)


def test_noise_level():
    s, clk = src(terrain="flat", noise_m=0.005)
    vals = []
    for i in range(2000):
        clk.t = i * 0.05
        vals.append(s.update((0, 0, 0), (0, 0, -0.2)).clearance_m)
    import numpy as np
    assert np.std(vals) == pytest.approx(0.005, rel=0.1)
    assert np.mean(vals) == pytest.approx(0.2, abs=0.001)


def test_dropout():
    s, _ = src(terrain="flat", dropout=[(2.0, 2.5)])
    assert s.update((0, 0, 0), (1.9, 0, -0.2)).valid
    assert not s.update((0, 0, 0), (2.2, 0, -0.2)).valid


def test_up_step_behind_a_drop_is_reported():
    """Landscape regression: the narrow box sits 25 cm after a drop. The first height change ahead is the
    drop, but the up-step behind it must win, or the drone only sees the box when it is under it."""
    s, _ = src(mode="10cm", terrain="landscape")
    e = s.update((0, 0, 0), (4.83, 0, -0.15))          # footprint still on the 5 cm step, drop at 4.943
    assert e.step_ahead_m == pytest.approx(0.05, abs=0.006)   # box top 10 cm vs current surface 5 cm
    assert e.step_distance_m == pytest.approx(5.193 - 4.83, abs=0.01)


@pytest.mark.parametrize("deg", [10, 15, 35, 45])
def test_ramp_angles(deg):
    t = Terrain.named(f"ramp{deg}")
    up, top, down = t.features
    assert math.degrees(t.slope((up.x0 + up.x1) / 2)) == pytest.approx(deg, abs=0.1)
    assert math.degrees(t.slope((down.x0 + down.x1) / 2)) == pytest.approx(-deg, abs=0.1)
    assert up.h1 == top.h0 == down.h0 == pytest.approx(0.15) and up.x1 == top.x0 and top.x1 == down.x0


def test_new_obstacle_shapes():
    tube = Terrain.named("tube")
    assert tube.height(1.05) == pytest.approx(0.10, abs=1e-3)           # tube top = diameter
    assert tube.height(1.0005) == pytest.approx(0.05, abs=0.01)         # steep sides from half height
    gap = Terrain.named("gap")
    assert gap.height(1.47) == 0.0 and gap.max_under(1.47, 0.12) == pytest.approx(0.15)   # gap < footprint
    sb = Terrain.named("slanted_box")
    assert sb.height(1.0) == pytest.approx(0.05) and sb.height(1.4) == pytest.approx(0.15)
    assert Terrain.named("low_bump").height(1.1) == pytest.approx(0.015)


def test_course_end_defined_for_every_course():
    from clearance_sources.fake_terrain import COURSE_END_X, COURSES
    for name, fs in COURSES.items():
        assert COURSE_END_X[name] > max((f.x1 for f in fs), default=0.0), name


def test_new_courses_are_textured():
    """The mixed courses use several surfaces, none of them textureless."""
    for name in ("slopes", "obstacles", "wedge", "tube"):
        assert "none" not in {f.texture for f in Terrain.named(name).features}
