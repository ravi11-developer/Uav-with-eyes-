"""B4: levelled points -> RANSAC planes -> height profile -> terrain map -> clearance + step flag.

Written by Claude A (Claude B had no repo access overnight; see Night log #20).

Why a map: with the camera 0.10 m ahead, tilted 60 deg, VFOV 51 deg, the nearest ground in view is
~0.12 m ahead of the drone centre, so the footprint (+-0.12 m) itself is never visible. Surfaces
are seen ahead, stored by world x, and used when the drone is above them.

Why vision-registered height: the map lives in its own vertical frame. Each new profile is aligned
to the already-mapped overlap ahead (median height offset) which gives the gear height in the map
frame (1-D visual odometry in z). The autopilot's baro height drifts (SITL: vz errors of several cm/s) and is
only a fallback when the overlap is too small. Horizontal x comes from the EKF/flow position.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass
class Plane:
    normal: np.ndarray           # unit, pointing up (n_z >= 0)
    d: float                     # n . p + d = 0
    inliers: np.ndarray          # indices into the input points

    @property
    def slope_rad(self) -> float:
        return math.acos(min(1.0, abs(self.normal[2])))


def fit_planes(points: np.ndarray, tol: float, max_planes: int = 4, iters: int = 150,
               min_inliers: int = 150, seed: int = 0) -> list[Plane]:
    """Sequential RANSAC: repeatedly take the plane with the most inliers (within tol), refit by
    least squares, remove its inliers. Vertical faces are found too (slope ~90 deg)."""
    rng = np.random.default_rng(seed)
    remaining = np.arange(len(points))
    planes = []
    while len(planes) < max_planes and len(remaining) >= min_inliers:
        P = points[remaining]
        idx = rng.integers(0, len(P), size=(iters, 3))
        a, b, c = P[idx[:, 0]], P[idx[:, 1]], P[idx[:, 2]]
        n = np.cross(b - a, c - a)
        norm = np.linalg.norm(n, axis=1)
        good = norm > 1e-9
        if not good.any():
            break
        n, a = n[good] / norm[good, None], a[good]
        d = -np.einsum("ij,ij->i", n, a)
        counts = (np.abs(P @ n.T + d) < tol).sum(axis=0)
        k = int(np.argmax(counts))
        if counts[k] < min_inliers:
            break
        inl = np.abs(P @ n[k] + d[k]) < tol
        # Least-squares refit on the inliers (SVD), then recompute inliers once.
        Q = P[inl]
        centroid = Q.mean(axis=0)
        normal = np.linalg.svd(Q - centroid, full_matrices=False)[2][-1]
        if normal[2] < 0:
            normal = -normal
        dd = -normal @ centroid
        inl = np.abs(P @ normal + dd) < tol
        planes.append(Plane(normal, float(dd), remaining[inl]))
        remaining = remaining[~inl]
    return planes


def height_profile(points: np.ndarray, half_width: float, bin_m: float = 0.01, min_count: int = 8,
                   pct: float = 95.0):
    """Surface height per x bin in the level frame (points with |y| < half_width): a high
    percentile, because clearance needs the highest surface: a bin at a box edge holds the front
    face, and approaching a box in 10 cm mode the face top edge is all the camera sees of it. Returns (x_centres, z, counts)."""
    p = points[np.abs(points[:, 1]) < half_width]
    if len(p) == 0:
        return np.empty(0), np.empty(0), np.empty(0, int)
    b = np.floor(p[:, 0] / bin_m).astype(int)
    order = np.argsort(b)
    b, z = b[order], p[order, 2]
    uniq, start, counts = np.unique(b, return_index=True, return_counts=True)
    keep = counts >= min_count
    zs = np.array([np.percentile(z[s:s + c], pct) for s, c in zip(start[keep], counts[keep])])
    return (uniq[keep] + 0.5) * bin_m, zs, counts[keep]


@dataclass
class TerrainEstimate:
    clearance_m: float
    step_ahead_m: float
    step_distance_m: float
    slope_rad: float
    n_points: int
    valid: bool
    registered: bool             # height from vision registration (False: EKF fallback)
    gear_height_m: float = math.nan   # gear height in the map frame (smooth: what the filter tracks)
    surface_m: float = math.nan       # highest mapped surface under the footprint, map frame


class TerrainMap:
    """1-D terrain map along world x with vision-registered height (see module doc)."""

    def __init__(self, cfg: dict, bin_m: float = 0.01, half_width: float = 0.10, step_threshold_m: float = 0.02,
                 min_overlap_bins: int = 6, alpha: float = 0.5, use_planes: bool = False, fill_gaps_m: float = 0.0):
        """use_planes: drop points that fit none of the RANSAC planes. Off by default: a small
        surface (the 10 cm narrow box top) has too few points for a plane and would be dropped.
        fill_gaps_m: unmapped bins under the footprint within this distance of mapped bins count as the HIGHER
        of their nearest mapped neighbours (conservative). For sparse surfaces such as ArUco tiles, where the
        surface between two tiles or past the last tile is never measured. 0 = off (stereo: dense points)."""
        self.fill_bins = int(round(fill_gaps_m / bin_m))
        self.cfg = cfg
        self.half = cfg["drone"]["footprint_half_length_m"]
        self.tol = cfg["ransac_inlier_m"]
        self.bin, self.half_width, self.step_thr = bin_m, half_width, step_threshold_m
        self.min_overlap, self.alpha, self.use_planes = min_overlap_bins, alpha, use_planes
        self.map: dict[int, float] = {}
        self.g = None                # gear height in the map frame
        self.last_z_ned = None

    def _key(self, xw: float) -> int:
        return int(math.floor(xw / self.bin))

    def update(self, points_level: np.ndarray, x_world: float, z_ned: float | None = None) -> TerrainEstimate:
        pts = points_level
        if self.use_planes and len(pts) > 300:
            planes = fit_planes(pts, self.tol)
            if planes:                                    # drop points that fit no surface (outliers)
                pts = pts[np.concatenate([p.inliers for p in planes])]
        xa, za, counts = height_profile(pts, self.half_width, self.bin)
        n = int(counts.sum()) if len(counts) else 0
        if len(xa) < 3:
            return TerrainEstimate(math.nan, 0.0, math.inf, 0.0, n, False, False)
        keys = np.array([self._key(x_world + x) for x in xa])

        # 1) register: gear height in the map frame from the overlap with the map
        registered = False
        if self.g is None:
            self.g = 0.0
            registered = True
        else:
            # Register only on smooth bins: at faces/edges the 95th-percentile height depends on the
            # viewpoint (more of a face is visible from higher up) and would bias the height.
            smooth = np.ones(len(za), bool)
            dz = np.abs(np.diff(za)) < 0.005
            smooth[1:] &= dz
            smooth[:-1] &= dz
            have = np.array([k in self.map and k - 1 in self.map and k + 1 in self.map and
                             abs(self.map[k + 1] - self.map[k - 1]) < 0.01 for k in keys]) & smooth
            if have.sum() >= self.min_overlap:
                s_map = np.array([self.map[k] for k in keys[have]])
                self.g = float(np.median(s_map - za[have]))
                registered = True
            elif z_ned is not None and self.last_z_ned is not None:
                self.g += -(z_ned - self.last_z_ned)          # fallback: EKF height change
        self.last_z_ned = z_ned

        # 2) update the map with this profile
        for k, z in zip(keys, za):
            s = self.g + z
            self.map[k] = s if k not in self.map else (1 - self.alpha) * self.map[k] + self.alpha * s

        # 3) clearance under the footprint (highest surface)
        # +-1 bin of padding: bin quantisation must never make the footprint look clear of an edge.
        k0, k1 = self._key(x_world - self.half) - 1, self._key(x_world + self.half) + 1
        fp = [self.map[k] for k in range(k0, k1 + 1) if k in self.map]
        if self.fill_bins:
            for k in range(k0, k1 + 1):
                if k in self.map:
                    continue
                near = [self.map[j] for j in (next((k - d for d in range(1, self.fill_bins + 1) if k - d in self.map), None),
                                              next((k + d for d in range(1, self.fill_bins + 1) if k + d in self.map), None))
                        if j is not None]
                if near:
                    fp.append(max(near))
        if not fp:                                       # nothing mapped under us yet: nearest seen surface
            fp = [self.map[keys[np.argmin(xa)]]]
        s_fp = max(fp)
        clearance = self.g - s_fp

        # 4) step ahead: first mapped bin beyond the footprint front that differs by > threshold
        # Up-steps take priority over drops: an obstacle behind a drop must not be hidden by it.
        step, dist = 0.0, math.inf
        ahead = [k for k in range(k1 + 1, max(keys) + 1) if k in self.map]
        ups = [k for k in ahead if self.map[k] - s_fp > self.step_thr]
        if ups:
            k = ups[0]
            top = max(self.map[j] for j in range(k, k + 11) if j in self.map)
            step, dist = top - s_fp, (k + 0.5) * self.bin - x_world
        else:
            downs = [k for k in ahead if s_fp - self.map[k] > self.step_thr]
            if downs:
                step, dist = self.map[downs[0]] - s_fp, (downs[0] + 0.5) * self.bin - x_world

        # 5) slope of the nearest visible surface (where the drone is about to be)
        near = xa < xa.min() + 0.06
        slope = math.atan(np.polyfit(xa[near], za[near], 1)[0]) if near.sum() >= 3 else 0.0
        return TerrainEstimate(clearance, step, dist, slope, n, True, registered, self.g, s_fp)

    def forget_behind(self, x_world: float, keep_m: float = 0.5):
        """Drop map bins more than keep_m behind the drone (bounded memory)."""
        lim = self._key(x_world - keep_m)
        for k in [k for k in self.map if k < lim]:
            del self.map[k]
