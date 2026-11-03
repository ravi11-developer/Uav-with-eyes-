"""Picture of the fake-terrain courses: side profiles, and what the stereo camera sees over each obstacle.

    python -m tools.plot_terrains --out reports/terrains

Writes profiles.png (every course, side view, coloured by surface texture) and camera_views.png (left camera
image + SGBM depth at the 10 cm setpoint, just before each new obstacle).
"""
from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from clearance_sources import load_config  # noqa: E402
from clearance_sources.fake_terrain import COURSE_END_X, COURSES, Terrain  # noqa: E402
from perception.depth import DepthEstimator  # noqa: E402
from sim.stereo_renderer import StereoRenderer, StereoRig  # noqa: E402

TEX_COLOUR = {None: "#b8925c", "cardboard": "#b8925c", "speckled": "#7d6a9e", "printed": "#3f7f6f"}
# (course, x of the drone centre for the camera view)
VIEWS = [("ramp10", 0.95), ("ramp45", 0.95), ("wedge", 0.95), ("slanted_box", 0.90), ("stairs", 0.95),
         ("gap", 1.30), ("low_bump", 0.95), ("tube", 0.92)]


def profiles(path: Path):
    names = list(COURSES)
    fig, axes = plt.subplots(len(names), 1, figsize=(11, 1.15 * len(names)), sharex=True)
    for ax, name in zip(axes, names):
        t = Terrain.named(name)
        xs = np.linspace(0, COURSE_END_X[name], 1500)
        ax.fill_between(xs, 0, t.heights(xs), color="#d9c3a0", lw=0)
        for f in t.features:                            # each piece in its texture's colour
            fx = np.linspace(f.x0, f.x1, 30)
            ax.fill_between(fx, 0, [f.height(x) for x in fx], color=TEX_COLOUR[f.texture], lw=0)
        ax.plot(xs, t.heights(xs), color="#222", lw=0.8)
        ax.set_ylim(0, 0.24)
        ax.set_yticks([0, 0.1, 0.2], ["0", "10", "20"])
        ax.text(0.01, 0.78, name, transform=ax.transAxes, fontsize=9, weight="bold")
        ax.axvline(COURSE_END_X[name], color="#c33", lw=0.8, ls="--")
        ax.grid(alpha=0.25)
    axes[-1].set_xlabel("distance along the course (m)   ·   red dashed: course end   ·   height in cm")
    handles = [plt.Rectangle((0, 0), 1, 1, color=c) for c in ("#b8925c", "#7d6a9e", "#3f7f6f")]
    fig.legend(handles, ["plain cardboard (default)", "speckled (sprayed / marker)", "printed pattern"],
               loc="upper right", ncol=3, fontsize=8, frameon=False)
    fig.tight_layout(rect=(0, 0, 1, 0.985))
    fig.savefig(path, dpi=110)
    plt.close(fig)


def camera_views(path: Path, mode: str = "10cm"):
    cfg = load_config(mode)
    r = StereoRenderer(StereoRig.from_config(cfg), texture="cardboard", ir_dots=True, scale=0.25, seed=1)
    de = DepthEstimator(cfg)
    fig, axes = plt.subplots(2, len(VIEWS), figsize=(2.3 * len(VIEWS), 3.6))
    for k, (name, x) in enumerate(VIEWS):
        t = Terrain.named(name)
        h = cfg["setpoint_m"] + t.max_under(x, cfg["drone"]["footprint_half_length_m"])
        o = r.render(t, x, h)
        Z = de.f * de.B / de.disparity(o["left"], o["right"])
        axes[0, k].imshow(o["left"], cmap="gray", vmin=0, vmax=255)
        axes[0, k].set_title(name, fontsize=9)
        axes[1, k].imshow(Z, cmap="turbo_r", vmin=0.12, vmax=0.45)
        for a in axes[:, k]:
            a.set_xticks([])
            a.set_yticks([])
    axes[0, 0].set_ylabel("left camera", fontsize=8)
    axes[1, 0].set_ylabel("SGBM depth\n(red near, blue far)", fontsize=8)
    fig.suptitle(f"What the Arducam sees just before each obstacle ({mode} mode, IR dots on)", fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="reports/terrains")
    a = ap.parse_args(argv)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    profiles(out / "profiles.png")
    camera_views(out / "camera_views.png")
    print(f"wrote {out / 'profiles.png'} and {out / 'camera_views.png'}")


if __name__ == "__main__":
    main()
