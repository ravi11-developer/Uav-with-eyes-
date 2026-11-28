"""Upload an ArduPilot .parm file over MAVLink and verify each value.

    python -m tools.load_params ardupilot/params_pushpak.parm [--url tcp:127.0.0.1:5760] [--check-only]
Prints one line per parameter: OK, MISMATCH (refused/clamped) or MISSING (not in this firmware, or a
sub-parameter that appears only after its *_TYPE/enable parameter is set and the board rebooted:
load, reboot, load again). Exit code 0 only if every parameter is OK.

ArduPilot sends and receives every value as a float (no bytewise integer encoding, unlike PX4).
"""
from __future__ import annotations

import argparse
import time

from pymavlink import mavutil


def parse_params(path):
    """ArduPilot .parm / Mission Planner format: 'NAME VALUE' or 'NAME,VALUE', '#' comments."""
    out = []
    for line in open(path):
        line = line.split("#")[0].strip()
        if not line:
            continue
        name, value = line.replace(",", " ").split()[:2]
        out.append((name, float(value)))
    return out


def same(a: float, b: float) -> bool:
    return abs(a - b) <= 1e-4 * max(1.0, abs(b))       # values travel as float32


def read_param(m, name, timeout=2.0):
    m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
    end = time.time() + timeout
    while time.time() < end:
        msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.3)
        if msg and msg.param_id == name:
            return msg
    return None


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("file")
    ap.add_argument("--url", default="tcp:127.0.0.1:5760")
    ap.add_argument("--check-only", action="store_true")
    a = ap.parse_args(argv)
    m = mavutil.mavlink_connection(a.url, source_system=246)
    if m.wait_heartbeat(timeout=30) is None:
        raise SystemExit("no heartbeat")
    bad = 0
    for name, value in parse_params(a.file):
        cur = read_param(m, name)
        if cur is None:
            print(f"MISSING   {name}")
            bad += 1
            continue
        if not a.check_only and not same(cur.param_value, value):
            for _ in range(3):
                m.mav.param_set_send(m.target_system, m.target_component, name.encode(), value, cur.param_type)
                new = read_param(m, name)
                if new is not None:
                    cur = new
                    if same(cur.param_value, value):
                        break
        ok = same(cur.param_value, value)
        bad += not ok
        print(f"{'OK' if ok else 'MISMATCH':9} {name} = {cur.param_value:g} (file {value:g})")
    print(f"{bad} problem(s)")
    m.close()
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
