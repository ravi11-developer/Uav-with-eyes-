"""A2: fake terrain clearance source for SITL (no Gazebo world needed).

The course is 1-D along world +x (north). The drone flies along +x with yaw 0.
Gear-bottom height above the floor is -z_ned, because the bridge (flight/bridge.py) takes the position at
arming as the origin, with the gear touching the floor.

clearance = gear height - highest terrain under the footprint + noise, delayed by latency.
"""
from __future__ import annotations

import math
import time
from collections import deque
from dataclasses import dataclass
from typing import Callable

import numpy as np

from .base import ClearanceEstimate


@dataclass(frozen=True)
class Feature:
    """Terrain piece from x0 to x1 whose top goes linearly from h0 to h1 (box: h0 == h1).
    texture: surface tag of this piece (used by the old stereo renderer, kept for the course definitions)."""
    x0: float
    x1: float
    h0: float
    h1: float
    name: str = ""
    texture: str | None = None

    def height(self, x: float) -> float:
        if not (self.x0 <= x <= self.x1):
            return 0.0
        if self.x1 == self.x0:
            return max(self.h0, self.h1)
        return self.h0 + (self.h1 - self.h0) * (x - self.x0) / (self.x1 - self.x0)


RAMP_DEG = 25.0
_RAMP_LEN = 0.15 / math.tan(math.radians(RAMP_DEG))

# name -> list of features. "course" is the full test course used in SITL.
COURSES: dict[str, list[Feature]] = {
    "flat": [],
    "box05": [Feature(1.0, 1.5, 0.05, 0.05, "box 5 cm")],
    "box10": [Feature(1.0, 1.5, 0.10, 0.10, "box 10 cm")],
    "box15": [Feature(1.0, 1.5, 0.15, 0.15, "box 15 cm")],
    "box20": [Feature(1.0, 1.5, 0.20, 0.20, "box 20 cm")],
    "ramp25": [Feature(1.0, 1.0 + _RAMP_LEN, 0.0, 0.15, "ramp 25 deg"),
               Feature(1.0 + _RAMP_LEN, 1.8, 0.15, 0.15, "ramp top")],
    "narrow": [Feature(1.0, 1.1, 0.10, 0.10, "narrow box 10 cm")],
    "course": [
        Feature(1.0, 1.4, 0.05, 0.05, "box 5 cm"),
        Feature(1.8, 2.3, 0.10, 0.10, "box 10 cm"),
        Feature(2.7, 3.2, 0.15, 0.15, "box 15 cm"),
        Feature(3.6, 4.1, 0.20, 0.20, "box 20 cm"),
        Feature(4.5, 4.5 + _RAMP_LEN, 0.0, 0.15, "ramp 25 deg"),
        Feature(4.5 + _RAMP_LEN, 5.2, 0.15, 0.15, "ramp top"),
        Feature(5.6, 5.7, 0.10, 0.10, "narrow box 10 cm"),
    ],
}
def _ramp_len(h0, h1, deg=RAMP_DEG):
    return abs(h1 - h0) / math.tan(math.radians(deg))


# One continuous landscape (no flat gaps between obstacles): steps up, a ramp up, a plateau,
# steps down, a ramp down, a ramp back up, a plateau, a drop, and a narrow box.
_L = []
_x = 0.8
for h0, h1, run, name in [
    (0.05, 0.05, 0.45, "step 5 cm"), (0.10, 0.10, 0.45, "step 10 cm"), (0.15, 0.15, 0.40, "step 15 cm"),
    (0.15, 0.20, None, "ramp up 25 deg"), (0.20, 0.20, 0.55, "plateau 20 cm"), (0.10, 0.10, 0.40, "step down 10 cm"),
    (0.10, 0.0, None, "ramp down 25 deg"), (0.0, 0.0, 0.35, "floor"), (0.0, 0.15, None, "ramp up 25 deg "),
    (0.15, 0.15, 0.50, "plateau 15 cm"), (0.05, 0.05, 0.40, "step down 5 cm"), (0.0, 0.0, 0.25, "floor "),
    (0.10, 0.10, 0.10, "narrow box 10 cm")]:
    run = _ramp_len(h0, h1) if run is None else run
    if max(h0, h1) > 0:
        _L.append(Feature(round(_x, 4), round(_x + run, 4), h0, h1, name))
    _x += run
COURSES["landscape"] = _L
COURSE_END_X = {"course": 6.2, "landscape": round(_x + 0.6, 3)}


class _Path:
    """Lays terrain pieces end to end along x (cursor starts at x0). Sizes are buildable from cardboard."""

    def __init__(self, x0: float = 0.8):
        self.x, self.features = x0, []

    def flat(self, run):
        self.x += run
        return self

    def piece(self, h0, h1, run, name, texture=None):
        if max(h0, h1) > 0:
            self.features.append(Feature(round(self.x, 4), round(self.x + run, 4), h0, h1, name, texture))
        self.x += run
        return self

    def ramp(self, h0, h1, deg, name, texture=None):
        return self.piece(h0, h1, _ramp_len(h0, h1, deg), name, texture)

    def tube(self, d, name, texture=None, n=12):
        """Cardboard tube of diameter d lying across the path: semicircular top, steep sides."""
        r = d / 2
        xs = [-r + d * k / n for k in range(n + 1)]
        hs = [r + math.sqrt(max(r * r - x * x, 0.0)) for x in xs]
        for xa, xb, ha, hb in zip(xs, xs[1:], hs, hs[1:]):
            self.features.append(Feature(round(self.x + xa + r, 4), round(self.x + xb + r, 4), ha, hb, name, texture))
        self.x += d
        return self


# Single obstacles (start at x = 1.0). Slant variety: gentle to steep ramps, each up to 15 cm, a 0.4 m top,
# and down again at the same angle.
for _deg in (10, 15, 35, 45):
    COURSES[f"ramp{_deg}"] = (_Path(1.0).ramp(0.0, 0.15, _deg, f"ramp up {_deg} deg").piece(0.15, 0.15, 0.4, "ramp top")
                              .ramp(0.15, 0.0, _deg, f"ramp down {_deg} deg").features)
COURSES["wedge"] = _Path(1.0).ramp(0.0, 0.10, 30, "wedge up 30 deg", "speckled") \
    .ramp(0.10, 0.0, 30, "wedge down 30 deg", "speckled").features
COURSES["slanted_box"] = _Path(1.0).piece(0.05, 0.15, 0.40, "slanted box 5->15 cm", "printed").features
COURSES["stairs"] = (_Path(1.0).piece(0.05, 0.05, 0.20, "stair 5 cm").piece(0.10, 0.10, 0.20, "stair 10 cm")
                     .piece(0.15, 0.15, 0.30, "stair top 15 cm").piece(0.10, 0.10, 0.20, "stair down 10 cm")
                     .piece(0.05, 0.05, 0.20, "stair down 5 cm").features)
COURSES["gap"] = (_Path(1.0).piece(0.15, 0.15, 0.40, "box 15 cm").flat(0.15).piece(0.15, 0.15, 0.40, "box 15 cm (after gap)")
                  .features)
COURSES["low_bump"] = _Path(1.0).piece(0.015, 0.015, 0.30, "sheet 1.5 cm", "printed").features
COURSES["tube"] = _Path(1.0).tube(0.10, "tube 10 cm", "speckled").features

# Mixed slants: gentle and steep ramps up and down, a wedge and a box with a slanted top.
COURSES["slopes"] = (_Path(0.8)
                     .ramp(0.0, 0.10, 10, "ramp up 10 deg").piece(0.10, 0.10, 0.30, "plateau 10 cm", "printed")
                     .ramp(0.10, 0.0, 35, "ramp down 35 deg").flat(0.35)
                     .ramp(0.0, 0.15, 15, "ramp up 15 deg", "speckled").piece(0.15, 0.15, 0.30, "plateau 15 cm")
                     .ramp(0.15, 0.0, 45, "ramp down 45 deg").flat(0.35)
                     .ramp(0.0, 0.10, 45, "ramp up 45 deg", "printed").piece(0.10, 0.10, 0.30, "plateau 10 cm ")
                     .ramp(0.10, 0.0, 15, "ramp down 15 deg").flat(0.35)
                     .ramp(0.0, 0.10, 30, "wedge up 30 deg", "speckled").ramp(0.10, 0.0, 30, "wedge down 30 deg", "speckled")
                     .flat(0.35)
                     .piece(0.05, 0.15, 0.40, "slanted box 5->15 cm", "printed").features)
# Practical obstacle mix: stairs up and down, two boxes with a gap narrower than the footprint, a thin sheet
# (below the 2 cm step threshold), a tube, and a box with a slanted top falling away.
COURSES["obstacles"] = (_Path(0.8)
                        .piece(0.05, 0.05, 0.20, "stair 5 cm").piece(0.10, 0.10, 0.20, "stair 10 cm", "printed")
                        .piece(0.15, 0.15, 0.30, "stair top 15 cm").piece(0.10, 0.10, 0.20, "stair down 10 cm", "printed")
                        .piece(0.05, 0.05, 0.20, "stair down 5 cm").flat(0.40)
                        .piece(0.12, 0.12, 0.35, "box 12 cm", "speckled").flat(0.15)
                        .piece(0.12, 0.12, 0.35, "box 12 cm (after gap)", "speckled").flat(0.40)
                        .piece(0.015, 0.015, 0.30, "sheet 1.5 cm", "printed").flat(0.40)
                        .tube(0.10, "tube 10 cm", "speckled").flat(0.40)
                        .piece(0.15, 0.06, 0.40, "slanted box 15->6 cm").features)
# Sudden changes: a tall box straight from the floor, a sudden 20 cm drop, a short box, a 6 cm plank on edge,
# a trench narrower than the footprint, and a 20 cm step right after a drop.
COURSES["sudden"] = (_Path(0.6)
                     .piece(0.20, 0.20, 0.50, "sudden box 20 cm").flat(0.25)
                     .piece(0.15, 0.15, 0.15, "short box 15 cm", "speckled").flat(0.30)
                     .piece(0.06, 0.06, 0.03, "plank on edge 6 cm", "printed").flat(0.30)
                     .piece(0.12, 0.12, 0.50, "plateau 12 cm").flat(0.12)
                     .piece(0.12, 0.12, 0.40, "plateau 12 cm (after trench)").flat(0.40)
                     .piece(0.20, 0.20, 0.30, "step 20 cm after drop", "speckled").features)


def random_course(seed: int, length_m: float = 5.0) -> list[Feature]:
    """Random cardboard course: boxes 2-20 cm (5-60 cm long), ramps 10-45 deg, flat gaps 0-40 cm, mixed textures."""
    rng = np.random.default_rng(seed)
    p, h = _Path(0.6), 0.0
    while p.x < 0.6 + length_m:
        kind = rng.choice(["box", "ramp", "gap"], p=[0.5, 0.25, 0.25])
        tex = rng.choice([None, "speckled", "printed"])
        if kind == "gap" or (kind == "ramp" and h > 0.15):
            if h > 0 and kind == "ramp":
                p.ramp(h, 0.0, float(rng.uniform(10, 45)), "random ramp down", tex)
            else:
                p.flat(float(rng.uniform(0.0, 0.4)))
            h = 0.0
        elif kind == "ramp":
            h1 = float(rng.uniform(h + 0.03, 0.20))
            p.ramp(h, h1, float(rng.uniform(10, 45)), "random ramp up", tex)
            h = h1
        else:
            h = round(float(rng.uniform(0.02, 0.20)), 3)
            p.piece(h, h, float(rng.uniform(0.05, 0.60)), f"random box {h * 100:.0f} cm", tex)
    return p.features


for _k in range(1, 9):
    COURSES[f"random{_k}"] = random_course(_k)
for _name, _fs in COURSES.items():
    COURSE_END_X.setdefault(_name, round(max((f.x1 for f in _fs), default=1.9) + 0.6, 3))


class Terrain:
    def __init__(self, features: list[Feature]):
        self.features = list(features)

    @classmethod
    def named(cls, name: str) -> "Terrain":
        return cls(COURSES[name])

    def height(self, x: float) -> float:
        return max((f.height(x) for f in self.features), default=0.0)

    def heights(self, xs) -> np.ndarray:
        return np.array([self.height(float(x)) for x in np.atleast_1d(xs)])

    def max_under(self, x: float, half: float, n: int = 25) -> float:
        """Highest surface in [x - half, x + half] (includes feature edges exactly)."""
        xs = list(np.linspace(x - half, x + half, n))
        for f in self.features:
            xs += [e for e in (f.x0, f.x1) if x - half <= e <= x + half]
        return float(self.heights(xs).max())

    def slope(self, x: float, dx: float = 0.005) -> float:
        return math.atan2(self.height(x + dx) - self.height(x - dx), 2 * dx)

    def label(self, x: float) -> str:
        for f in self.features:
            if f.x0 <= x <= f.x1:
                return f.name
        return "flat"


def lookahead_m(cfg: dict) -> float:
    """Horizontal reach of the camera view ahead of the drone centre at the setpoint height."""
    cam, st = cfg["drone"]["camera"], cfg["drone"]["stereo"]
    vfov = 2 * math.atan(math.tan(math.radians(st["hfov_deg"] / 2)) * st["image_height"] / st["image_width"])
    far_angle = math.radians(cam["tilt_deg"]) - vfov / 2
    h_cam = cfg["setpoint_m"] + cam["height_above_gear_bottom_m"]
    return cam["offset_ahead_of_centre_m"] + h_cam / math.tan(far_angle)


class FakeTerrainSource:
    """ClearanceSource that reads a known terrain profile instead of cameras."""

    def __init__(self, cfg: dict, terrain: str | Terrain = "course", noise_m: float = 0.003,
                 latency_s: float = 0.05, dropout: list[tuple[float, float]] | None = None,
                 step_threshold_m: float = 0.02, seed: int = 0,
                 clock: Callable[[], float] = time.monotonic):
        self.terrain = Terrain.named(terrain) if isinstance(terrain, str) else terrain
        self.half = cfg["drone"]["footprint_half_length_m"]
        self.lookahead = lookahead_m(cfg)
        self.noise_m = noise_m
        self.latency_s = latency_s
        self.dropout = dropout or []          # x ranges where "vision" is lost
        self.step_threshold_m = step_threshold_m
        self.rng = np.random.default_rng(seed)
        self.clock = clock
        self._hist: deque[tuple[float, ClearanceEstimate]] = deque()
        self._last: ClearanceEstimate | None = None
        from perception.filter import HeightFilter
        # Rate like the vision pipeline's: the Kalman-filtered *height* rate (smooth, no kick at box edges),
        # not the derivative of the noisy clearance (3 mm noise / 0.05 s ~ 8 cm/s of rate noise per tick).
        self._height_filter = HeightFilter(meas_std=max(noise_m, 1e-3), timeout_s=math.inf)

    def truth(self, position_ned) -> float:
        x, _, z = position_ned
        return -z - self.terrain.max_under(x, self.half)

    def _step_ahead(self, x: float) -> tuple[float, float]:
        """Up-steps take priority: an obstacle behind a drop must not be hidden by the drop.
        Returns (height of the highest surface within 0.1 m of the first up-edge, distance to that edge),
        else the first drop, else (0, inf)."""
        h_now = self.terrain.max_under(x, self.half)
        ds = np.arange(0.0, self.lookahead + 1e-9, 0.005)
        hs = np.array([self.terrain.height(x + self.half + d) for d in ds])
        up = np.nonzero(hs - h_now > self.step_threshold_m)[0]
        if len(up):
            i = up[0]
            return float(hs[i:i + 21].max() - h_now), float(self.half + ds[i])
        down = np.nonzero(h_now - hs > self.step_threshold_m)[0]
        if len(down):
            return float(hs[down[0]] - h_now), float(self.half + ds[down[0]])
        return 0.0, math.inf

    def _measure(self, t: float, position_ned) -> ClearanceEstimate:
        x = position_ned[0]
        if any(a <= x <= b for a, b in self.dropout):
            return ClearanceEstimate.invalid(t)
        n = float(self.rng.normal(0.0, self.noise_m))
        c = self.truth(position_ned) + n
        _, rate, _ = self._height_filter.update(t, -position_ned[2] + n)
        step, dist = self._step_ahead(x)
        return ClearanceEstimate(t, c, rate, step, dist, self.terrain.slope(x), True, 1000)

    def update(self, attitude_rpy, position_ned) -> ClearanceEstimate:
        t = self.clock()
        self._hist.append((t, self._measure(t, position_ned)))
        # Output the newest measurement that is at least latency_s old.
        out = None
        while self._hist and self._hist[0][0] <= t - self.latency_s:
            out = self._hist.popleft()[1]
        if out is None:
            if self._last is None:
                return ClearanceEstimate.invalid(t)
            out = self._last
        else:
            out = ClearanceEstimate(t, out.clearance_m, out.rate_mps, out.step_ahead_m, out.step_distance_m,
                                    out.slope_rad, out.valid, out.n_points)
        self._last = out
        return out
