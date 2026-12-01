"""Drone entry point (runs on the Raspberry Pi 4, started by pi/pushpak.service).

    python -m flight.main --url /dev/serial0,921600 --clearance aruco --camera real --position aruco
The clearance source (aruco on the drone), the camera (real on the drone) and the horizontal position source (aruco
markers or mocap; no GPS, no optical flow indoors) come from config/modes.yaml, whose defaults are for SITL;
--clearance, --camera and --position override them (pi/pushpak.service passes all three).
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
from .position_sources import make_position_source


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="/dev/serial0,921600")
    ap.add_argument("--mode", default=None)
    ap.add_argument("--course-end-x", type=float, default=6.2)
    ap.add_argument("--log-dir", default=str(Path.home() / "pushpak_logs"))
    ap.add_argument("--clearance", default=None, choices=["fake", "vision", "aruco"],
                    help="clearance source (default: config/modes.yaml clearance_source)")
    ap.add_argument("--camera", default=None, choices=["simulated", "real"],
                    help="camera source (default: config/modes.yaml camera_source)")
    ap.add_argument("--position", default=None, help="aruco | mocap (default: config/modes.yaml position_source)")
    ap.add_argument("--tfluna", default=None,
                    help="TF-Luna on a Pi UART, e.g. /dev/ttyAMA3,115200: LOGGED ONLY (never control)")
    a = ap.parse_args(argv)

    cfg = load_config(a.mode)
    if a.clearance:
        cfg["clearance_source"] = a.clearance
    if a.camera:
        cfg["camera_source"] = a.camera
    bridge = MavlinkBridge(a.url, rate_hz=cfg["rate_hz"])
    source = make_source(cfg)
    log_dir = Path(a.log_dir)
    log_dir.mkdir(parents=True, exist_ok=True)
    pos_src = make_position_source(a.position or cfg["position_source"], cfg, bridge, source,
                                   log_dir=log_dir)
    if pos_src is not None:
        pos_src.start()                         # streams the position from boot: the EKF needs it before arming
    if a.tfluna:
        from .tfluna import TFLunaLogger
        TFLunaLogger(a.tfluna, log_path=str(log_dir / f"{time.strftime('%Y%m%d_%H%M%S')}_tfluna.csv")).start()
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
