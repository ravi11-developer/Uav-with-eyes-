"""Terrain under the marker course and the constant-clearance height profile.

The map file (line/markers_*.yaml) may have a `terrain:` list of surfaces along the course, in metres (course
frame: x along the line, height above the floor):
    [x_start, x_end, height]                       flat surface (box top, platform)
    [x_start, x_end, height_start, height_end]     ramp: straight from height_start at x_start to height_end at x_end
Where no surface is listed, the floor (height 0) is assumed. Without a `terrain:` list the course is flat (the old
line demo). Markers lying on a ramp are tilted with it: see ramp_slope() and marker_pose.load_map().

Target height for a clearance c (landing-gear bottom above whatever is below it):

    raw(x)    = highest surface under the drone's footprint at x, +- (half length + margin), + c
    target(x) = raw, but rising/falling at most `slope` (= climb rate / top speed): the climb starts early
                enough that the drone is at the new height before its frame reaches a step, and it only comes
                down after the whole frame has passed the edge.

So over every surface the landing gear is c above it, and nothing under the frame is ever closer than c.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml


MAX_RAMP_DEG = 45.0          # steeper is not a ramp the camera can read markers on (perception.aruco keeps markers
                             # facing up within ~72 deg; the solver assumes markers lie on the listed surface)


def _height(seg: tuple[float, float, float, float], x: float) -> float:
    """Height of surface `seg` = (x0, x1, h0, h1) at x (x clamped into the segment)."""
    x0, x1, h0, h1 = seg
    if h0 == h1:
        return h0
    u = min(max((x - x0) / (x1 - x0), 0.0), 1.0)
    return h0 + (h1 - h0) * u


@dataclass
class Terrain:
    segments: list[tuple[float, float, float, float]]   # (x0, x1, h_start, h_end), metres, x0 < x1; flat: h0 == h1

    @classmethod
    def load(cls, path: Path | str) -> "Terrain":
        d = yaml.safe_load(Path(path).read_text()) or {}
        segs = []
        for s in d.get("terrain") or []:
            if len(s) not in (3, 4):
                raise ValueError(f"terrain segment {s} in {path}: give [x0, x1, h] or [x0, x1, h_start, h_end]")
            v = [float(e) for e in s]                  # a null height raises: measure it first
            x0, x1, h0 = v[:3]
            h1 = v[3] if len(v) == 4 else h0
            if not x0 < x1:
                raise ValueError(f"terrain segment {s} in {path}: x_start must be < x_end")
            for h in (h0, h1):
                if not 0.0 <= h <= 1.0:
                    raise ValueError(f"terrain segment {s} in {path}: height {h} m out of 0..1 m")
            if np.degrees(np.arctan(abs(h1 - h0) / (x1 - x0))) > MAX_RAMP_DEG:
                raise ValueError(f"terrain segment {s} in {path}: ramp steeper than {MAX_RAMP_DEG:.0f} deg "
                                 "(list a step as two flat surfaces instead)")
            segs.append((x0, x1, h0, h1))
        return cls(sorted(segs))

    @property
    def flat(self) -> bool:
        return not any(max(h0, h1) > 0 for _, _, h0, h1 in self.segments)

    def surface(self, x: float) -> float:
        """Height of the surface at exactly x (floor = 0)."""
        return max([_height(s, x) for s in self.segments if s[0] <= x <= s[1]], default=0.0)

    def under(self, x: float, half: float) -> float:
        """Highest surface anywhere in [x - half, x + half] (what the drone's footprint can touch)."""
        # a ramp is straight: its highest point inside the window is at one end of the overlap
        return max([max(_height(s, max(s[0], x - half)), _height(s, min(s[1], x + half)))
                    for s in self.segments if s[0] <= x + half and s[1] >= x - half], default=0.0)

    def ramp_slope(self, x: float, z: float, tol: float = 0.03) -> float:
        """Slope (rad, + rising along x) of the ramp a marker at (x, z) lies on: a ramp segment that covers x
        and whose surface there is within `tol` of z. 0.0 when it lies on a flat surface or the floor."""
        for x0, x1, h0, h1 in self.segments:
            if h0 != h1 and x0 <= x <= x1 and abs(_height((x0, x1, h0, h1), x) - z) <= tol:
                return float(np.arctan2(h1 - h0, x1 - x0))
        return 0.0

    def profile(self, clearance: float, half: float, slope: float, step: float = 0.005) -> "HeightProfile":
        """Target height along x for this clearance; half = footprint half length + margin (m);
        slope = max height change per metre along the line (climb rate / top speed)."""
        lo = min([s[0] for s in self.segments], default=0.0) - half - 2.0
        hi = max([s[1] for s in self.segments], default=0.0) + half + 2.0
        xs = np.arange(lo, hi + step, step)
        # window one grid step wider: between grid points the interpolated height must never be under raw
        raw = np.array([self.under(x, half + step) for x in xs]) + clearance
        # Cone dilation: z(x) = max_x' raw(x') - slope |x - x'|  (two sweeps)
        z = raw.copy()
        d = slope * step
        for i in range(1, len(z)):
            z[i] = max(z[i], z[i - 1] - d)
        for i in range(len(z) - 2, -1, -1):
            z[i] = max(z[i], z[i + 1] - d)
        return HeightProfile(xs, z, clearance)


@dataclass
class HeightProfile:
    xs: np.ndarray
    z: np.ndarray
    clearance: float

    def __call__(self, x: float) -> float:
        return float(np.interp(x, self.xs, self.z))

    def slope_at(self, x: float, dx: float = 0.002) -> float:
        return (self(x + dx) - self(x - dx)) / (2 * dx)

    def max_between(self, x0: float, x1: float) -> float:
        lo, hi = min(x0, x1), max(x0, x1)
        sel = (self.xs >= lo) & (self.xs <= hi)
        return float(max(self.z[sel].max() if sel.any() else -np.inf, self(lo), self(hi)))
