"""Drone entry point (runs on the Pi 5, started by pi/pushpak.service).

    python -m flight.main --url /dev/ttyAMA0,921600
The clearance source comes from config/modes.yaml (vision on the drone).
Nothing moves until the pilot arms and flips the FS-i6X mode switch to GUIDED.
Each run writes ~/pushpak_logs/<date>_<mode>.csv for tools/analyze_logs.py.
"""
from __future__ import annotations

import argparse
import csv
import dataclasses
import time
from pathlib import Path

from clearance_sources import load_config, make_source

from .bridge import MavlinkBridge
from .mission import Mission


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="/dev/ttyAMA0,921600")
    ap.add_argument("--mode", default=None)
    ap.add_argument("--course-end-x", type=float, default=6.2)
    ap.add_argument("--log-dir", default=str(Path.home() / "pushpak_logs"))
    ap.add_argument("--mtf01", default=None,
                    help="MTF-01 on a Pi UART (wiring option B), e.g. /dev/ttyAMA2,115200: "
                         "forward flow to ArduPilot, log the ToF as ground truth")
    a = ap.parse_args(argv)

    cfg = load_config(a.mode)
    bridge = MavlinkBridge(a.url, rate_hz=cfg["rate_hz"])
    source = make_source(cfg)
    log_dir = Path(a.log_dir)
    log_dir.mkdir(parents=True, exist_ok=True)
    if a.mtf01:
        from .mtf01 import Mtf01Forwarder
        Mtf01Forwarder(a.mtf01, bridge.m, log_path=str(log_dir / f"{time.strftime('%Y%m%d_%H%M%S')}_mtf01_tof.csv")).start()
    while True:                                 # one mission per GUIDED engagement
        m = Mission(cfg, bridge, source, course_end_x=a.course_end_x, pilot_starts=True)
        result = m.run()
        out = log_dir / f"{time.strftime('%Y%m%d_%H%M%S')}_{cfg['mode']}.csv"
        with out.open("w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow([f.name for f in dataclasses.fields(m.log[0])])
            w.writerows(dataclasses.astuple(r) for r in m.log)
        print(f"mission {result}; log {out}")
        for e in m.events:
            print(e)
        while bridge.in_guided():               # wait for the pilot to leave GUIDED before re-arming
            bridge.step()


if __name__ == "__main__":
    main()
