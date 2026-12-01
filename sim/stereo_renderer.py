"""B1: synthetic stereo pairs with the exact Arducam B0266 geometry.

STEREO METHOD, KEPT AS HISTORY (2026-12-01): the drone now uses one OV9281 + ArUco markers
(clearance_sources/aruco.py, camera/mono.py; README.md). This still runs in simulation with clearance_source: vision.

Written by Claude A because Claude B had no repo access overnight (see Night log #20).

Geometry (config/drone.yaml): 2x OV9281, 1280x800, HFOV 75 deg, baseline 60 mm, ideal rectified pair
(same orientation, offset along the camera x axis), tilted 60 deg below horizontal, 0.12 m above
the gear bottom and 0.10 m ahead of the drone centre. Monochrome, no IR-cut filter.

Scene: the same 1-D terrain as clearance_sources/fake_terrain.py (boxes, ramp, narrow box),
extruded along y. Rays are intersected analytically with the piecewise-linear height field
(tops) and the vertical faces at its discontinuities.

Appearance: plain cardboard (low-contrast procedural texture) or printed (high contrast),
optional 850 nm dot pattern from a projector between the cameras (no shadows), Lambert
lighting, Gaussian blur (defocus) and sensor noise.

Frames: render world is FLU (x forward, y left, z up, z = 0 floor). Camera frame is OpenCV
(x right, y down, z forward). Ground-truth depth is the OpenCV z of the left camera.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import gaussian_filter, map_coordinates

from clearance_sources.fake_terrain import Terrain
from perception.geometry import attitude_matrix, camera_rotation


@dataclass
class StereoRig:
    width: int = 1280
    height: int = 800
    hfov_deg: float = 75.0
    baseline_m: float = 0.060
    tilt_deg: float = 60.0
    cam_height_above_gear_m: float = 0.12
    cam_ahead_m: float = 0.10

    @classmethod
    def from_config(cls, cfg: dict) -> "StereoRig":
        c, s = cfg["drone"]["camera"], cfg["drone"]["stereo"]
        return cls(s["image_width"], s["image_height"], s["hfov_deg"], s["baseline_m"], c["tilt_deg"],
                   c["height_above_gear_bottom_m"], c["offset_ahead_of_centre_m"])

    @property
    def fx(self) -> float:
        return (self.width / 2) / math.tan(math.radians(self.hfov_deg / 2))

    def K(self, scale: float = 1.0) -> np.ndarray:
        f = self.fx * scale
        return np.array([[f, 0, self.width * scale / 2], [0, f, self.height * scale / 2], [0, 0, 1.0]])

    def rotation(self, roll: float = 0.0, pitch: float = 0.0) -> np.ndarray:
        """Camera axes in the FLU world (see perception.geometry.camera_rotation)."""
        return camera_rotation(self.tilt_deg, roll, pitch)


def _segments(terrain: Terrain):
    """Piecewise-linear height field: list of (xa, xb, ha, hb) and vertical faces (xe, h_left, h_right)."""
    xs = sorted({0.0} | {f.x0 for f in terrain.features} | {f.x1 for f in terrain.features})
    eps = 1e-7
    segs = [(-1e3, xs[0], 0.0, 0.0)]
    for xa, xb in zip(xs, xs[1:]):
        segs.append((xa, xb, terrain.height(xa + eps), terrain.height(xb - eps)))
    segs.append((xs[-1], 1e3, 0.0, 0.0))
    faces = []
    for x in xs:
        hl, hr = terrain.height(x - eps), terrain.height(x + eps)
        if abs(hl - hr) > 1e-6:
            faces.append((x, hl, hr))
    return segs, faces


def raycast(terrain: Terrain, origin: np.ndarray, dirs: np.ndarray):
    """Return t (distance along each unit ray), hit points (N,3), normals (N,3)."""
    segs, faces = _segments(terrain)
    ox, oy, oz = origin
    dx, dz = dirs[:, 0], dirs[:, 2]
    n = dirs.shape[0]
    t_best = np.full(n, np.inf)
    normal = np.zeros((n, 3))
    with np.errstate(divide="ignore", invalid="ignore"):
        for xa, xb, ha, hb in segs:
            k = (hb - ha) / (xb - xa)
            t = (ha + k * (ox - xa) - oz) / (dz - k * dx)
            x = ox + t * dx
            ok = (t > 1e-6) & (x >= xa - 1e-9) & (x <= xb + 1e-9) & (t < t_best)
            t_best[ok] = t[ok]
            nrm = np.array([-k, 0.0, 1.0]) / math.hypot(k, 1.0)
            normal[ok] = nrm
        for xe, hl, hr in faces:
            t = (xe - ox) / dx
            z = oz + t * dz
            ok = (t > 1e-6) & (z >= min(hl, hr) - 1e-9) & (z <= max(hl, hr) + 1e-9) & (t < t_best)
            t_best[ok] = t[ok]
            normal[ok] = np.array([-np.sign(hr - hl), 0.0, 0.0])
    pts = origin[None, :] + t_best[:, None] * dirs
    return t_best, pts, normal


class _Noise2D:
    """Tileable value noise (several octaves) sampled at world coordinates in metres."""

    def __init__(self, rng, size=256, cell_m=0.004, octaves=4):
        self.grids = [rng.random((size, size)) for _ in range(octaves)]
        self.size, self.cell, self.octaves = size, cell_m, octaves

    def __call__(self, a, b):
        out = np.zeros_like(a)
        amp, total = 1.0, 0.0
        for i, g in enumerate(self.grids):
            s = self.cell * (2.0 ** (self.octaves - 1 - i))
            u = (a / s) % self.size
            v = (b / s) % self.size
            out += amp * map_coordinates(g, [u, v], order=1, mode="grid-wrap")
            total += amp
            amp *= 0.6
        return out / total - 0.5            # roughly zero-mean, +-0.5


# Contrast of the surface texture. "speckled": cardboard sprayed or marker-scribbled for stereo texture.
TEXTURES = {"none": 0.0, "cardboard": 0.18, "speckled": 0.45, "printed": 1.0}


class StereoRenderer:
    def __init__(self, rig: StereoRig, texture: str = "cardboard", ir_dots: bool = True,
                 n_dots: int = 6000, dot_strength: float = 0.45, noise_std: float = 2.0,
                 blur_px: float = 0.6, seed: int = 0, scale: float = 1.0):
        """scale < 1 renders a smaller image (e.g. 0.25 -> 320x200, the SGBM working size)."""
        self.rig, self.texture, self.ir_dots = rig, texture, ir_dots
        self.dot_strength, self.noise_std, self.blur_px, self.scale = dot_strength, noise_std, blur_px, scale
        self.rng = np.random.default_rng(seed)
        self.tex = _Noise2D(np.random.default_rng(seed + 1))
        # Dot pattern in the projector's normalised image plane (a pseudo-random pattern, like a
        # diffractive dot projector). Rendered as Gaussian dots via a lookup image.
        res = 1024
        self.dot_res = res
        img = np.zeros((res, res))
        p = np.random.default_rng(seed + 2).integers(0, res, size=(n_dots, 2))
        img[p[:, 0], p[:, 1]] = 1.0
        self.dot_img = gaussian_filter(img, 1.3) * (2 * math.pi * 1.3 ** 2)
        self.proj_half_fov = math.radians(40.0)
        W, H = int(round(rig.width * scale)), int(round(rig.height * scale))
        K = rig.K(scale)
        u, v = np.meshgrid(np.arange(W) + 0.5, np.arange(H) + 0.5)
        self.size = (H, W)
        self.rays_cam = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u)], -1).reshape(-1, 3)
        self.rays_cam /= np.linalg.norm(self.rays_cam, axis=1, keepdims=True)
        self.K = K

    def camera_origins(self, x_drone: float, gear_height: float, R: np.ndarray, A: np.ndarray):
        """A: drone attitude matrix; the camera mount offset rotates with the drone about the gear origin."""
        mount = np.array([self.rig.cam_ahead_m, 0.0, self.rig.cam_height_above_gear_m])
        centre = np.array([x_drone, 0.0, gear_height]) + A @ mount
        half = R[:, 0] * self.rig.baseline_m / 2           # camera x axis = right
        return centre - half, centre + half, centre        # left, right, projector

    def _shade(self, pts, normals, t, proj_origin, R, terrain=None):
        with np.errstate(invalid="ignore", divide="ignore", over="ignore"):   # rays that hit nothing are inf
            return self._shade_inner(pts, normals, t, proj_origin, R, terrain)

    def _shade_inner(self, pts, normals, t, proj_origin, R, terrain=None):
        top = normals[:, 2] > 0.5
        # Texture coordinates: tops use (x, y), vertical faces use (y, z).
        a = np.where(top, pts[:, 0], pts[:, 2])
        b = pts[:, 1]
        strength = np.full(len(pts), TEXTURES[self.texture])
        for f in (terrain.features if terrain is not None else []):
            if f.texture is not None:                       # this piece's own surface (tops and faces, not the floor)
                on = (pts[:, 0] >= f.x0 - 1e-6) & (pts[:, 0] <= f.x1 + 1e-6) & (pts[:, 2] > 1e-4)
                strength[on] = TEXTURES[f.texture]
        albedo = 0.55 + strength * self.tex(a, b)
        light = 0.35 + 0.65 * np.clip(normals @ np.array([0.3, 0.2, 0.93]), 0, 1)
        img = albedo * light
        if self.ir_dots:
            pc = (pts - proj_origin) @ R                        # into projector (= camera) axes
            with np.errstate(divide="ignore", invalid="ignore"):
                un = pc[:, 0] / pc[:, 2]
                vn = pc[:, 1] / pc[:, 2]
            s = math.tan(self.proj_half_fov)
            iu = (un / s * 0.5 + 0.5) * self.dot_res
            iv = (vn / s * 0.5 + 0.5) * self.dot_res
            inside = (pc[:, 2] > 0) & (np.abs(un) < s) & (np.abs(vn) < s)
            dots = np.zeros_like(img)
            dots[inside] = map_coordinates(self.dot_img, [iv[inside], iu[inside]], order=1)
            dist = np.linalg.norm(pts - proj_origin, axis=1)
            falloff = np.clip((0.3 / np.maximum(dist, 1e-3)) ** 2, 0, 2)      # 1/r^2, 1 at 30 cm
            img = img + self.dot_strength * dots * falloff
        img[~np.isfinite(t)] = 0.05                              # nothing hit (above horizon)
        return img

    def render(self, terrain: Terrain, x_drone: float, gear_height: float, roll: float = 0.0, pitch: float = 0.0):
        """Return dict: left, right (uint8 HxW), depth_left (m, OpenCV z), disparity_left (px), K, baseline."""
        R = self.rig.rotation(roll, pitch)
        left_o, right_o, proj_o = self.camera_origins(x_drone, gear_height, R, attitude_matrix(roll, pitch))
        dirs = self.rays_cam @ R.T
        out = {}
        for name, o in (("left", left_o), ("right", right_o)):
            t, pts, nrm = raycast(terrain, o, dirs)
            img = self._shade(pts, nrm, t, proj_o, R, terrain).reshape(self.size)
            if self.blur_px > 0:
                img = gaussian_filter(img, self.blur_px)
            img = img * 255 + self.rng.normal(0, self.noise_std, img.shape)
            out[name] = np.clip(img, 0, 255).astype(np.uint8)
            if name == "left":
                depth = (t * self.rays_cam[:, 2]).reshape(self.size)
                out["depth_left"] = depth
                out["disparity_left"] = self.K[0, 0] * self.rig.baseline_m / depth
        out["K"] = self.K
        out["baseline_m"] = self.rig.baseline_m
        return out


def generate(out_dir, mode="10cm", terrain="course", x_start=0.0, x_end=6.2, step_m=0.05,
             texture="cardboard", ir_dots=True, scale=1.0, seed=0):
    """Render a fly-along sequence at the mode's setpoint height. Writes left/right PNGs and
    ground_truth.json (per frame: x, gear height, true clearance, step ahead, terrain label)."""
    import json
    from pathlib import Path

    from PIL import Image

    from clearance_sources import load_config
    from clearance_sources.fake_terrain import FakeTerrainSource

    cfg = load_config(mode)
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    src = FakeTerrainSource(cfg, terrain=terrain, noise_m=0.0, latency_s=0.0, clock=lambda: 0.0)
    r = StereoRenderer(StereoRig.from_config(cfg), texture=texture, ir_dots=ir_dots, scale=scale, seed=seed)
    frames = []
    for i, x in enumerate(np.arange(x_start, x_end + 1e-9, step_m)):
        h = cfg["setpoint_m"] + src.terrain.max_under(x, src.half)      # drone holds the setpoint
        o = r.render(src.terrain, float(x), h)
        Image.fromarray(o["left"]).save(out / f"{i:04d}_left.png")
        Image.fromarray(o["right"]).save(out / f"{i:04d}_right.png")
        e = src._measure(0.0, (float(x), 0.0, -h))
        frames.append({"i": i, "x": round(float(x), 4), "gear_height_m": round(h, 4),
                       "clearance_m": round(src.truth((x, 0.0, -h)), 4), "step_ahead_m": e.step_ahead_m,
                       "step_distance_m": None if math.isinf(e.step_distance_m) else e.step_distance_m,
                       "slope_rad": e.slope_rad, "terrain": src.terrain.label(x)})
    meta = {"mode": mode, "terrain": terrain, "texture": texture, "ir_dots": ir_dots, "K": o["K"].tolist(),
            "baseline_m": o["baseline_m"], "size": list(o["left"].shape), "frames": frames}
    (out / "ground_truth.json").write_text(json.dumps(meta, indent=1))
    return meta


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description="Render a synthetic stereo sequence with ground truth")
    ap.add_argument("out_dir")
    ap.add_argument("--mode", default="10cm")
    ap.add_argument("--terrain", default="course")
    ap.add_argument("--texture", default="cardboard", choices=list(TEXTURES))
    ap.add_argument("--no-dots", action="store_true")
    ap.add_argument("--step", type=float, default=0.05)
    ap.add_argument("--scale", type=float, default=1.0)
    a = ap.parse_args()
    m = generate(a.out_dir, a.mode, a.terrain, step_m=a.step, texture=a.texture, ir_dots=not a.no_dots, scale=a.scale)
    print(f"{len(m['frames'])} frames -> {a.out_dir}")
