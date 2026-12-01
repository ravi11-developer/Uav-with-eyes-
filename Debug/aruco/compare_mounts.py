"""Compare camera mounts (tilt angle, landscape/portrait) for ArUco terrain markers.

For one OV9281 eye (640x400, 75 deg across the long side) mounted 0.10 m ahead of the drone centre and
0.12 m above the skid bottom, it reports:
  - how many 80 mm markers (10 cm pitch) are always fully in view on flat floor, with sideways drift;
  - the "warning distance" for an up-step: how far the drone's front still is from a box when the first
    full marker on the box top comes into view (positive = seen before arrival, '--' = never);
and draws a side-view figure of the current 60 deg mount vs. the recommended 45 deg portrait mount.

Geometry only (pinhole camera, flat surfaces, level drone). Run from the repo root:
    .venv/bin/python Debug/aruco/compare_mounts.py
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

OUT = Path(__file__).resolve().parent
CAM_FWD, CAM_UP, FRONT = 0.10, 0.12, 0.12    # camera ahead of centre, above skids; drone half-length
S, PITCH, INSET = 0.08, 0.10, 0.01           # marker size, spacing, marker inset from a box edge
F = 640 / 2 / np.tan(np.radians(37.5))
HALF_LONG, HALF_SHORT = np.radians(37.5), np.arctan(200 / F)


def camera(tilt_deg, portrait):
    w, h = (400, 640) if portrait else (640, 400)
    t = np.radians(tilt_deg)
    z = np.array([np.cos(t), 0, -np.sin(t)])
    x = np.array([0, -1.0, 0])
    R = np.stack([x, np.cross(z, x), z])     # world (X fwd, Y left, Z up) -> camera

    def visible(corners, cam):
        uv = []
        for P in corners:
            p = R @ (P - cam)
            if p[2] <= 0.01:
                return False
            uv.append((F * p[0] / p[2] + w / 2, F * p[1] / p[2] + h / 2))
        uv = np.array(uv)
        return bool((uv[:, 0] > 8).all() and (uv[:, 0] < w - 8).all() and (uv[:, 1] > 8).all() and (uv[:, 1] < h - 8).all())
    return visible


def flat_marker(xc, yc, z):
    return [np.array([xc + a * S / 2, yc + b * S / 2, z]) for a, b in [(-1, -1), (1, -1), (1, 1), (-1, 1)]]


def min_visible(vis, clearance, drift):
    worst = 99
    for x0 in np.linspace(0, PITCH, 21):
        cam = np.array([CAM_FWD, drift, clearance + CAM_UP])
        worst = min(worst, sum(vis(flat_marker(k * PITCH - x0, 0, 0), cam) for k in range(-6, 14)))
    return worst


def step_warning(vis, clearance, box):
    """Distance (m) from the drone's front to the box edge when a full top marker first appears."""
    cam = np.array([CAM_FWD, 0, clearance + CAM_UP])
    if cam[2] <= box + 0.02:
        return None
    for edge in np.arange(0.80, -0.10, -0.005):
        if vis(flat_marker(edge + INSET + S / 2, 0, box), cam):
            return edge - FRONT
    return None


MOUNTS = [(60, False), (60, True), (45, False), (45, True), (75, False), (90, False)]


def table():
    print("mount              | min markers in view, drift 0/10/15 cm | up-step warning (cm) for box 5/10/15 cm")
    print("                   |   10 cm mode   |   20 cm mode         |   10 cm mode     |   20 cm mode")
    for tilt, portrait in MOUNTS:
        vis = camera(tilt, portrait)
        mv = {c: "/".join(str(min_visible(vis, c, d)) for d in (0, 0.10, 0.15)) for c in (0.10, 0.20)}
        sw = {}
        for c in (0.10, 0.20):
            vals = [step_warning(vis, c, b) for b in (0.05, 0.10, 0.15)]
            sw[c] = "/".join("--" if v is None else f"{v * 100:+.0f}" for v in vals)
        name = f"{tilt}° {'portrait' if portrait else 'landscape'}"
        print(f"{name:18s} | {mv[0.10]:14s} | {mv[0.20]:20s} | {sw[0.10]:16s} | {sw[0.20]}")


def figure():
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.2), sharey=True)
    for ax, (tilt, portrait, title) in zip(axs, [(60, False, "Current: 60° down, landscape"),
                                                 (45, True, "Recommended: 45° down, portrait (turned 90°)")]):
        clearance, box = 0.10, 0.15
        vis = camera(tilt, portrait)
        warn = step_warning(vis, clearance, box)
        edge = FRONT + (warn if warn is not None else 0.0)
        # drone at x = 0, box starts at `edge`
        ax.fill_between([-0.4, edge], -0.01, 0, color="#c8a26b")
        ax.add_patch(plt.Rectangle((edge, -0.01), 0.6, box + 0.01, color="#c8a26b"))
        ax.add_patch(plt.Rectangle((edge + INSET, box), S, 0.006, color="black"))
        ax.add_patch(plt.Rectangle((-FRONT, clearance), 2 * FRONT, CAM_UP, color="0.3", alpha=0.85))
        cam = np.array([CAM_FWD, clearance + CAM_UP])
        half = HALF_SHORT if not portrait else HALF_LONG
        t = np.radians(tilt)
        for a in (t - half, t + half):
            L = 0.6
            ax.plot([cam[0], cam[0] + L * np.cos(a)], [cam[1], cam[1] - L * np.sin(a)], color="#e0a400", lw=1.2)
        ax.plot(*cam, "o", color="#e0a400")
        if warn is not None and warn > 0.03:
            ax.annotate("", xy=(edge, clearance + 0.005), xytext=(FRONT, clearance + 0.005),
                        arrowprops=dict(arrowstyle="<->", color="#d1495b"))
            ax.text((FRONT + edge) / 2, clearance + 0.012, f"{warn * 100:+.0f} cm warning", color="#d1495b",
                    ha="center", fontsize=9)
        else:
            ax.text(0.05, 0.33, "too late: the drone reaches the box\nbefore it can read a box-top marker",
                    color="#d1495b", ha="left", fontsize=9)
        ax.set_title(f"{title}\n10 cm mode, 15 cm box: first full box-top marker appears", fontsize=10)
        ax.set_xlim(-0.2, 0.85); ax.set_ylim(-0.02, 0.40); ax.set_aspect("equal")
        ax.set_xlabel("m (drone centre at 0)")
    axs[0].set_ylabel("height (m)")
    fig.tight_layout()
    fig.savefig(OUT / "mount_comparison.png", dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    table()
    figure()
