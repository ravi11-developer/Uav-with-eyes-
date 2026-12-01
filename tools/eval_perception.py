"""B7: perception accuracy per scene type, +-IR dots, failure cases, speed.

STEREO METHOD, KEPT AS HISTORY (2026-12-01): the drone now uses one OV9281 + ArUco markers
(clearance_sources/aruco.py, camera/mono.py; README.md). This still runs in simulation with clearance_source: vision.

    python -m tools.eval_perception --out reports/perception      (~10-15 min on the laptop)

For every (mode, terrain) the drone path comes from the closed-loop mission with the fake
source (sitl.sim_vehicle), so the views are the ones the drone really gets. Each sampled pose is
rendered (sim/stereo_renderer, 320x200) and run through depth -> terrain map; the estimate is
compared with the exact fake-terrain truth. Writes results.json + a markdown table.
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np

from clearance_sources import load_config
from clearance_sources.fake_terrain import FakeTerrainSource, Terrain
from flight.mission import Mission
from perception.depth import DepthEstimator
from perception.terrain import TerrainMap
from sim.stereo_renderer import StereoRenderer, StereoRig
from sitl.sim_vehicle import SimVehicle

TERRAINS = {"flat": 1.5, "box05": 2.2, "box10": 2.2, "box15": 2.2, "box20": 2.2, "ramp25": 2.5, "narrow": 2.0}


def trajectory(mode, terrain, end_x, seed=1):
    cfg = load_config(mode)
    v = SimVehicle(dt=0.05, seed=seed)
    src = FakeTerrainSource(cfg, terrain=terrain, clock=v.time, seed=seed)
    m = Mission(cfg, v, src, course_end_x=end_x)
    m.run()
    return [(r.x, -r.z) for r in m.log if r.state in ("CLIMB", "FOLLOW")]


def evaluate(mode, terrain, traj, every=3, **render_kw):
    cfg = load_config(mode)
    truth = FakeTerrainSource(cfg, terrain=terrain, noise_m=0, latency_s=0, clock=lambda: 0.0)
    r = StereoRenderer(StereoRig.from_config(cfg), scale=0.25, seed=2, **render_kw)
    de, tm = DepthEstimator(cfg), TerrainMap(cfg)
    errs, invalid = [], 0
    for x, g in traj[::every]:
        o = r.render(truth.terrain, x, g)
        res = de.compute(o["left"], o["right"])
        if res.valid_fraction < 0.25:                   # same quality gate as VisionSource
            invalid += 1
            continue
        est = tm.update(res.points_level, x, -g)
        if not est.valid:
            invalid += 1
            continue
        errs.append(est.clearance_m - truth.truth((x, 0, -g)))
    e = np.array(errs)
    n = len(traj[::every])
    if len(e) == 0:
        return {"frames": n, "valid_ratio": 0.0}
    return {"frames": n, "valid_ratio": round(1 - invalid / n, 3),
            "max_optimistic_cm": round(float(e.max()) * 100, 2),
            "p95_abs_cm": round(float(np.percentile(np.abs(e), 95)) * 100, 2),
            "median_abs_cm": round(float(np.median(np.abs(e))) * 100, 2),
            "mean_cm": round(float(e.mean()) * 100, 2),
            "frames_optimistic_over_1cm": int((e > 0.01).sum())}


def speed(mode="10cm", n=50):
    cfg = load_config(mode)
    o = StereoRenderer(StereoRig.from_config(cfg)).render(Terrain.named("box10"), 0.7, 0.1)
    de, tm = DepthEstimator(cfg), TerrainMap(cfg)
    for _ in range(3):
        tm.update(de.compute(o["left"], o["right"]).points_level, 0.7, -0.1)
    t0 = time.perf_counter()
    for _ in range(n):
        res = de.compute(o["left"], o["right"])
    t1 = time.perf_counter()
    for _ in range(n):
        tm.update(res.points_level, 0.7, -0.1)
    t2 = time.perf_counter()
    return {"depth_ms": round((t1 - t0) / n * 1000, 1), "terrain_ms": round((t2 - t1) / n * 1000, 1)}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="reports/perception")
    ap.add_argument("--modes", nargs="*", default=["10cm", "20cm"])
    ap.add_argument("--every", type=int, default=3)
    a = ap.parse_args(argv)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    res = {"accuracy": {}, "failure": {}, "speed": speed()}
    for mode in a.modes:
        for terrain, end in TERRAINS.items():
            traj = trajectory(mode, terrain, end)
            for dots in (True, False):
                key = f"{mode}/{terrain}/{'dots' if dots else 'plain'}"
                res["accuracy"][key] = evaluate(mode, terrain, traj, a.every, ir_dots=dots)
                print(key, res["accuracy"][key], flush=True)
    traj = trajectory("10cm", "box10", 2.2)
    cases = {"no texture, no dots": dict(texture="none", ir_dots=False),
             "no texture + dots": dict(texture="none", ir_dots=True),
             "cardboard, heavy noise (sigma 8)": dict(ir_dots=False, noise_std=8.0),
             "cardboard + dots, heavy noise (sigma 8)": dict(ir_dots=True, noise_std=8.0),
             "cardboard + dots, defocus blur 2 px": dict(ir_dots=True, blur_px=2.0)}
    for name, kw in cases.items():
        res["failure"][name] = evaluate("10cm", "box10", traj, a.every, **kw)
        print(name, res["failure"][name], flush=True)
    (out / "results.json").write_text(json.dumps(res, indent=1))
    print(f"wrote {out}/results.json")


if __name__ == "__main__":
    main()
