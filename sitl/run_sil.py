"""C2 software-in-the-loop: the full vision pipeline closes the loop.

STEREO METHOD, KEPT AS HISTORY (2026-12-01): the drone now uses one OV9281 + ArUco markers
(clearance_sources/aruco.py, camera/mono.py; README.md). This still runs in simulation with clearance_source: vision.

    python -m sitl.run_sil --mode 10cm              # Python vehicle model, sim time (fast)
    python -m sitl.run_sil --mode 10cm --ap         # ArduCopter SITL (sitl/fresh_ardupilot.sh first), real time

Each control tick: vehicle TRUE pose -> sim/stereo_renderer (what the Arducam would see) ->
VisionSource (SGBM -> terrain map -> filter) -> controller/mission -> vehicle. The fake-terrain
truth is logged next to the vision estimate (truth_m) for tools/analyze_logs.py.
"""
from __future__ import annotations

import argparse
import csv
import dataclasses
import time
from pathlib import Path

import numpy as np

from clearance_sources import load_config
from clearance_sources.fake_terrain import COURSE_END_X, FakeTerrainSource
from clearance_sources.vision import VisionSource
from flight.mission import Mission

LOG_DIR = Path(__file__).resolve().parent / "logs"


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", default=None)
    ap.add_argument("--terrain", default="course")
    ap.add_argument("--ap", action="store_true", help="ArduCopter SITL instead of the Python model")
    ap.add_argument("--url", default="tcp:127.0.0.1:5760")
    ap.add_argument("--no-dots", action="store_true")
    ap.add_argument("--texture", default="cardboard")
    ap.add_argument("--rate", type=float, default=None, help="control rate (default config rate_hz)")
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args(argv)

    cfg = load_config(a.mode)
    if a.rate:
        cfg["rate_hz"] = a.rate
    if a.ap:
        from flight.bridge import MavlinkBridge
        veh = MavlinkBridge(a.url, rate_hz=cfg["rate_hz"], ground_truth=True)
    else:
        from sitl.sim_vehicle import SimVehicle
        veh = SimVehicle(dt=1 / cfg["rate_hz"], seed=a.seed)
    vision = VisionSource(cfg, terrain=a.terrain, clock=veh.time, ir_dots=not a.no_dots, texture=a.texture,
                          seed=a.seed)
    truth = FakeTerrainSource(cfg, terrain=a.terrain, clock=veh.time)
    m = Mission(cfg, veh, vision, course_end_x=COURSE_END_X.get(a.terrain, 2.5))
    t0 = time.time()
    result = m.run()
    wall = time.time() - t0
    for e in m.events:
        print(e)
    LOG_DIR.mkdir(exist_ok=True)
    out = LOG_DIR / f"{cfg['mode']}_{a.terrain}_sil{'-ap' if a.ap else ''}{'-nodots' if a.no_dots else ''}_{time.strftime('%H%M%S')}.csv"
    with out.open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow([f.name for f in dataclasses.fields(m.log[0])] + ["truth_m", "terrain"])
        for r in m.log:
            w.writerow(list(dataclasses.astuple(r)) + [f"{truth.truth((r.x, 0, r.z)):.4f}", truth.terrain.label(r.x)])
    f = [r for r in m.log if r.state == "FOLLOW"]
    tr = np.array([truth.truth((r.x, 0, r.z)) for r in f])
    est = np.array([r.clearance_m for r in f])
    print(f"result={result} log={out}")
    print(f"FOLLOW: min TRUE clearance {tr.min():.3f} m (floor {cfg['failsafe_floor_m']}), vision-truth p95 "
          f"{np.nanpercentile(np.abs(est - tr), 95):.4f} m, max optimistic {np.nanmax(est - tr):+.4f} m, "
          f"{wall / len(m.log) * 1000:.0f} ms/tick")
    if a.ap:
        veh.close()
    return 0 if result == "DONE" else 1


if __name__ == "__main__":
    raise SystemExit(main())
