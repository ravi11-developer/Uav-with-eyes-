#!/usr/bin/env python3
"""Save ALL of the Pixhawk's parameters to a .parm file (do this before loading a new .parm, e.g. line/params_line.parm).

    python3 tools/backup_params.py --url /dev/ttyACM0                 # Pixhawk on the laptop's USB
    python3 tools/backup_params.py --url /dev/serial0,115200          # from the Pi (TELEM1)

Writes ardupilot/backups/pixhawk_<date>.parm and prints the firmware version and board.
To restore: python -m tools.load_params <that file> --url <same>  (or QGC / Mission Planner "Load from file").
"""
from __future__ import annotations

import argparse
import os
import time
from pathlib import Path

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description="Back up all Pixhawk parameters.")
    ap.add_argument("--url", required=True, help="e.g. /dev/ttyACM0 or /dev/serial0,115200")
    ap.add_argument("--out", default=str(Path(__file__).resolve().parent / "param_backups"))
    a = ap.parse_args()
    m = mavutil.mavlink_connection(a.url, source_system=247)
    hb = m.wait_heartbeat(timeout=30)
    if hb is None:
        raise SystemExit(f"no heartbeat on {a.url}")
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                            mavutil.mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0)
    v = m.recv_match(type="AUTOPILOT_VERSION", blocking=True, timeout=3)
    if v is not None:
        fw = v.flight_sw_version
        print(f"Firmware {fw >> 24 & 255}.{fw >> 16 & 255}.{fw >> 8 & 255} (type {fw & 255}), "
              f"board id {v.board_version >> 16}, vehicle type {hb.type} (2 = quadrotor)")
    m.mav.param_request_list_send(m.target_system, m.target_component)
    params, total, last = {}, None, time.time()
    while time.time() - last < 3.0:
        msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
        if msg is None:
            continue
        last = time.time()
        params[msg.param_id] = msg.param_value
        total = msg.param_count
        if total and len(params) >= total:
            break
    if not params:
        raise SystemExit("no parameters received")
    if total and len(params) < total:
        for i in range(total):                             # fetch any that were dropped
            m.mav.param_request_read_send(m.target_system, m.target_component, b"", i)
            msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
            if msg is not None:
                params[msg.param_id] = msg.param_value
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    f = out / time.strftime("pixhawk_%Y%m%d_%H%M%S.parm")
    with open(f, "w") as fh:
        fh.write(f"# Pixhawk parameter backup {time.strftime('%Y-%m-%d %H:%M:%S')} from {a.url}\n")
        for name in sorted(params):
            fh.write(f"{name} {params[name]:.7g}\n")
    print(f"{len(params)} of {total} parameters saved to {f}")


if __name__ == "__main__":
    main()
