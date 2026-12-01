"""Horizontal position sources for the EKF (external navigation, VISION_POSITION_ESTIMATE).

    make_position_source(kind, cfg, vehicle, clearance_source, **kw) -> object with start() / stop(), or None

kind (config/modes.yaml position_source):
  gps    - SITL only: the simulator's GPS, nothing to send (returns None)
  aruco  - flight/marker_position.py: drone x, y, yaw from the ArUco markers (no-mocap setup)
  mocap  - flight/mocap.py: motion-capture rigid body (mocap_exp branch)
Each source module registers itself in SOURCES when it exists on the branch.
"""
from __future__ import annotations

import importlib

# kind -> "module:factory"; the factory takes (cfg, vehicle, clearance_source, **kw)
SOURCES = {
    "aruco": "flight.marker_position:MarkerPositionSource",
    "mocap": "flight.mocap:MocapPositionSource",
}


def make_position_source(kind: str, cfg: dict, vehicle, clearance_source=None, **kw):
    if kind in (None, "", "gps"):
        return None
    if kind not in SOURCES:
        raise ValueError(f"unknown position_source {kind!r}; choose from gps, {', '.join(SOURCES)}")
    mod, name = SOURCES[kind].split(":")
    try:
        factory = getattr(importlib.import_module(mod), name)
    except ModuleNotFoundError as e:
        raise ValueError(f"position_source {kind!r} is not on this branch ({e})") from e
    return factory(cfg, vehicle, clearance_source, **kw)
