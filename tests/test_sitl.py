"""ArduCopter SITL integration tests (A1/A3). Opt-in: needs a running container.

    sitl/fresh_ardupilot.sh && AP_SITL=1 .venv/bin/python -m pytest tests/test_sitl.py
"""
import os

import numpy as np
import pytest

pytestmark = pytest.mark.skipif(os.environ.get("AP_SITL") != "1", reason="set AP_SITL=1 with SITL running")


def test_takeoff_follow_land_20cm_flat():
    from clearance_sources import load_config
    from clearance_sources.fake_terrain import FakeTerrainSource
    from flight.bridge import MavlinkBridge
    from flight.mission import Mission

    cfg = load_config("20cm")
    b = MavlinkBridge(rate_hz=cfg["rate_hz"], ground_truth=True)
    try:
        src = FakeTerrainSource(cfg, terrain="flat", clock=b.time)
        m = Mission(cfg, b, src, course_end_x=1.0)
        assert m.run() == "DONE", m.events
    finally:
        b.close()
    c = np.array([r.clearance_m for r in m.log if r.state == "FOLLOW"])
    assert len(c) > 20
    assert c.min() > cfg["failsafe_floor_m"]
    assert abs(np.median(c) - 0.20) < 0.03
