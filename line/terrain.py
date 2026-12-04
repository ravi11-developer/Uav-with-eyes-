"""Terrain under the marker course and the constant-clearance height profile.

The map file (line/markers_*.yaml) may have a `terrain:` list of flat surfaces along the course,
[x_start, x_end, height] in metres (course frame: x along the line, height above the floor). Where no surface is
listed, the floor (height 0) is assumed. Without a `terrain:` list the course is flat (the old line demo).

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


@dataclass
class Terrain:
    segments: list[tuple[float, float, float]]          # (x0, x1, height), metres, x0 < x1

    @classmethod
    def load(cls, path: Path | str) -> "Terrain":
        d = yaml.safe_load(Path(path).read_text()) or {}
        segs = []
        for s in d.get("terrain") or []:
            x0, x1, h = (float(v) for v in s)          # a null height raises: measure it first
            if not x0 < x1:
                raise ValueError(f"terrain segment {s} in {path}: x_start must be < x_end")
            if not 0.0 <= h <= 1.0:
                raise ValueError(f"terrain segment {s} in {path}: height {h} m out of 0..1 m")
            segs.append((x0, x1, h))
        return cls(sorted(segs))

    @property
    def flat(self) -> bool:
        return not any(h > 0 for _, _, h in self.segments)

    def surface(self, x: float) -> float:
        """Height of the surface at exactly x (floor = 0)."""
        return max([h for x0, x1, h in self.segments if x0 <= x <= x1], default=0.0)

    def under(self, x: float, half: float) -> float:
        """Highest surface anywhere in [x - half, x + half] (what the drone's footprint can touch)."""
        return max([h for x0, x1, h in self.segments if x0 <= x + half and x1 >= x - half], default=0.0)

    def profile(self, clearance: float, half: float, slope: float, step: float = 0.005) -> "HeightProfile":
        """Target height along x for this clearance; half = footprint half length + margin (m);
        slope = max height change per metre along the line (climb rate / top speed)."""
        lo = min([x0 for x0, _, _ in self.segments], default=0.0) - half - 2.0
        hi = max([x1 for _, x1, _ in self.segments], default=0.0) + half + 2.0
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
