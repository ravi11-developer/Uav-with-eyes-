import math

import numpy as np
import pytest

from camera.arducam import split_side_by_side
from clearance_sources import ClearanceSource, load_config, make_source
from clearance_sources.fake_terrain import FakeTerrainSource
from clearance_sources.vision import VisionSource


class Clock:
    t = 0.0

    def __call__(self):
        return self.t


def test_split_side_by_side():
    f = np.zeros((800, 2560), np.uint8)
    f[:, 1280:] = 7
    left, right = split_side_by_side(f)
    assert left.shape == right.shape == (800, 1280) and right.min() == 7 and left.max() == 0
    l3, _ = split_side_by_side(np.dstack([f, f, f]))
    assert l3.shape == (800, 1280)


def test_make_source_vision():
    cfg = load_config("20cm")
    cfg["clearance_source"] = "vision"
    src = make_source(cfg, terrain="flat")
    assert isinstance(src, VisionSource) and isinstance(src, ClearanceSource)


@pytest.mark.parametrize("mode", ["20cm", "10cm"])
def test_vision_matches_truth_over_a_box(mode):
    """Constant height over box10: vision clearance vs the exact fake-terrain truth."""
    cfg = load_config(mode)
    clk = Clock()
    vs = VisionSource(cfg, terrain="box10", clock=clk)
    truth = FakeTerrainSource(cfg, terrain="box10", noise_m=0, latency_s=0, clock=clk)
    g = cfg["setpoint_m"] + 0.12                       # high enough to pass over the 10 cm box
    errs, rates = [], []
    for i, x in enumerate(np.arange(0.3, 1.8, 0.01)):
        clk.t = i * 0.1                                  # 0.1 m/s
        e = vs.update((0.0, 0.0, 0.0), (x, 0.0, -g))
        assert e.valid
        errs.append(e.clearance_m - truth.truth((x, 0, -g)))
        rates.append(e.rate_mps)
    errs = np.array(errs)
    assert errs.max() < 0.01                           # never optimistic by more than 1 cm
    assert np.percentile(np.abs(errs), 90) < 0.015
    assert np.abs(rates[20:]).max() < 0.05              # constant height: no rate kicks at the edges


def test_step_flag_and_vision_loss():
    cfg = load_config("20cm")
    clk = Clock()

    class Frames:
        """Wraps SimFrames; returns black images (no texture) after a given time."""
        pose_aware = True

        def __init__(self):
            from clearance_sources.vision import SimFrames
            self.sim = SimFrames(cfg, terrain="box15", clock=clk)

        def read(self, att, pos):
            left, right, t = self.sim.read(att, pos)
            if clk.t > 2.0:
                left, right = np.zeros_like(left), np.zeros_like(right)
            return left, right, t

    vs = VisionSource(cfg, frames=Frames(), clock=clk)
    for i, x in enumerate(np.arange(0.4, 0.76, 0.02)):
        clk.t = i * 0.1
        e = vs.update((0, 0, 0), (x, 0, -0.20))
    assert e.step_ahead_m == pytest.approx(0.15, abs=0.02) and e.step_distance_m == pytest.approx(1.0 - x, abs=0.03)
    for k in range(1, 10):
        clk.t = 2.0 + k * 0.1
        e = vs.update((0, 0, 0), (x, 0, -0.20))
    assert not e.valid and math.isnan(e.clearance_m)  # vision lost after the 0.5 s timeout


def test_untextured_view_is_not_trusted():
    """B7 failure case: plain grey surface, no dots -> SGBM garbage must not be reported as valid."""
    cfg = load_config("10cm")
    clk = Clock()
    vs = VisionSource(cfg, terrain="flat", clock=clk, texture="none", ir_dots=False)
    for i in range(12):
        clk.t = i * 0.1
        e = vs.update((0, 0, 0), (0.1 * i * 0.1, 0, -0.10))
    assert vs.rejected_frames == 12 and not e.valid
    ok = VisionSource(cfg, terrain="flat", clock=clk, texture="none", ir_dots=True)   # projector fixes it
    e = ok.update((0, 0, 0), (0, 0, -0.10))
    assert e.valid and ok.rejected_frames == 0 and abs(e.clearance_m - 0.10) < 0.01
