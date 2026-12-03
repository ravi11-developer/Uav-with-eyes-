import math

import numpy as np
import pytest

from perception.terrain import fit_planes, height_profile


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
