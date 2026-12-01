"""Shared contract between the perception side (B) and the flight side (A).

Units are SI. Frames: body FRD, world NED (autopilot local frame), camera OpenCV.
Clearance is positive: vertical distance from the bottom of the landing gear
to the surface directly below.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Protocol, runtime_checkable

import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent
CONFIG_DIR = REPO_ROOT / "config"


@dataclass
class ClearanceEstimate:
    t: float                 # seconds, monotonic
    clearance_m: float       # under footprint, after filtering
    rate_mps: float          # d(clearance)/dt
    step_ahead_m: float      # height of next step (+ up, - down), 0 if none
    step_distance_m: float   # horizontal distance to that step, inf if none
    slope_rad: float         # surface slope under the drone
    valid: bool              # False -> vision lost
    n_points: int

    @classmethod
    def invalid(cls, t: float) -> "ClearanceEstimate":
        """Estimate to publish when no measurement is available."""
        return cls(t, math.nan, 0.0, 0.0, math.inf, 0.0, False, 0)


@runtime_checkable
class ClearanceSource(Protocol):
    def update(
        self,
        attitude_rpy: tuple[float, float, float],
        position_ned: tuple[float, float, float],
    ) -> ClearanceEstimate: ...


def _deep_merge(base: dict, over: dict) -> dict:
    out = dict(base)
    for k, v in over.items():
        out[k] = _deep_merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def load_config(mode: str | None = None, config_dir: Path = CONFIG_DIR) -> dict:
    """Return {'mode', 'clearance_source', 'camera_source', 'drone', **per-mode values}.

    `mode` overrides the `mode:` key in modes.yaml ('20cm' or '10cm').
    """
    modes = yaml.safe_load((config_dir / "modes.yaml").read_text())
    drone = yaml.safe_load((config_dir / "drone.yaml").read_text())
    mode = mode or modes["mode"]
    if mode not in modes["modes"]:
        raise ValueError(f"unknown mode {mode!r}; choose from {list(modes['modes'])}")
    cfg = _deep_merge(modes.get("common", {}), modes["modes"][mode])
    cfg.update(mode=mode, clearance_source=modes["clearance_source"],
               camera_source=modes["camera_source"], position_source=modes.get("position_source", "gps"),
               drone=drone)
    return cfg


def make_source(cfg: dict, **kwargs) -> ClearanceSource:
    """Build the clearance source named by cfg['clearance_source'] (fake | vision | aruco)."""
    kind = cfg["clearance_source"]
    if kind == "fake":
        from .fake_terrain import FakeTerrainSource
        return FakeTerrainSource(cfg, **kwargs)
    if kind == "vision":
        from .vision import VisionSource
        return VisionSource(cfg, **kwargs)
    if kind == "aruco":
        from .aruco import ArucoSource
        return ArucoSource(cfg, **kwargs)
    raise ValueError(f"unknown clearance_source {kind!r}")
