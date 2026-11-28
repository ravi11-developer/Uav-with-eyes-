"""Fly the clearance mission against ArduCopter SITL (or the Python model with --sim).

    python -m sitl.run_mission --mode 20cm                 # needs sitl/fresh_ardupilot.sh
    python -m sitl.run_mission --mode 10cm --sim           # no SITL, Python vehicle model
Writes sitl/logs/<mode>_<terrain>_<time>.csv (pi-side log, same columns as on the drone).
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
from flight.mission import Mission

LOG_DIR = Path(__file__).resolve().parent / "logs"


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", default=None, help="20cm | 15cm | 10cm (default: config/modes.yaml)")
    ap.add_argument("--terrain", default="course")
    ap.add_argument("--end-x", type=float, default=None)
    ap.add_argument("--sim", action="store_true", help="Python vehicle model instead of ArduCopter SITL")
    ap.add_argument("--url", default="tcp:127.0.0.1:5760")
    ap.add_argument("--noise", type=float, default=0.003)
    ap.add_argument("--latency", type=float, default=0.05)
    ap.add_argument("--ekf-height", action="store_true",
                    help="fake clearance from the EKF height instead of simulator ground truth")
    a = ap.parse_args(argv)

    cfg = load_config(a.mode)
    if a.sim:
        from sitl.sim_vehicle import SimVehicle
        veh = SimVehicle(dt=1 / cfg["rate_hz"])
    else:
        from flight.bridge import MavlinkBridge
        veh = MavlinkBridge(a.url, rate_hz=cfg["rate_hz"], ground_truth=not a.ekf_height)
    src = FakeTerrainSource(cfg, terrain=a.terrain, noise_m=a.noise, latency_s=a.latency, clock=veh.time)
    end_x = a.end_x if a.end_x is not None else COURSE_END_X.get(a.terrain, 2.5)
    m = Mission(cfg, veh, src, course_end_x=end_x)
    result = m.run()
    for e in m.events:
        print(e)

    LOG_DIR.mkdir(exist_ok=True)
    out = LOG_DIR / f"{cfg['mode']}_{a.terrain}_{'sim' if a.sim else 'ap'}_{time.strftime('%H%M%S')}.csv"
    fields = [f.name for f in dataclasses.fields(m.log[0])] + ["truth_m", "terrain"]
    with out.open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(fields)
        for r in m.log:
            truth = -r.z - src.terrain.max_under(r.x, src.half)
            w.writerow(list(dataclasses.astuple(r)) + [f"{truth:.4f}", src.terrain.label(r.x)])
    rows = [r for r in m.log if r.state == "FOLLOW"]
    truth = np.array([-r.z - src.terrain.max_under(r.x, src.half) for r in rows])
    print(f"result={result} log={out}")
    if len(truth):
        print(f"FOLLOW: min clearance {truth.min():.3f} m (floor {cfg['failsafe_floor_m']}), "
              f"RMSE vs setpoint {np.sqrt(np.mean((truth - cfg['setpoint_m']) ** 2)):.3f} m")
    if not a.sim:
        veh.close()
    return 0 if result == "DONE" else 1


if __name__ == "__main__":
    raise SystemExit(main())
