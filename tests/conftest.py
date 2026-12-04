import os
import sys
from pathlib import Path

import pytest

# MAVLink 2 everywhere, as on the drone (flight/bridge.py sets it before pymavlink is imported); test files
# that import pymavlink first would otherwise get the v1 dialect without extension fields (flow_rate_x/y).
os.environ.setdefault("MAVLINK20", "1")
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))


class _NoseCameraYaml:
    """yaml module stand-in for clearance_sources.base: drone.yaml as read, but with the camera at the NOSE."""

    def __init__(self, real):
        self._real = real

    def __getattr__(self, name):
        return getattr(self._real, name)

    def safe_load(self, text):
        d = self._real.safe_load(text)
        if isinstance(d, dict) and isinstance(d.get("mono_camera"), dict):
            d["mono_camera"]["mount_yaw_deg"] = 0.0
            d["mono_camera"]["mount_roll_deg"] = 0.0
        return d


@pytest.fixture(autouse=True)
def nose_camera(monkeypatch):
    """This suite tests the terrain-clearance stack (flight/main.py, sitl/run_aruco.py), whose simulator flies
    nose-first along +x with the camera looking ahead. The real drone now has the camera at the TAIL
    (config/drone.yaml mount_yaw_deg 180, flown tail-first by line/line_nav.py; line/test_line.py tests that).
    The clearance stack has not been adapted to a tail camera, so here the camera is put back at the nose."""
    import clearance_sources.base as base
    monkeypatch.setattr(base, "yaml", _NoseCameraYaml(base.yaml))
