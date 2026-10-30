"""Upload a QGC .params file to PX4 over MAVLink and verify each value.

    python -m tools.load_params px4/params_pushpak.params --url udpin:0.0.0.0:14540
Prints one line per parameter: OK, MISMATCH (PX4 clamped/refused) or MISSING (not in this firmware).
Exit code 0 only if every parameter is OK.
"""
from __future__ import annotations

import argparse
import struct
import time

from pymavlink import mavutil


def parse_params(path):
    out = []
    for line in open(path):
        line = line.split("#")[0].strip()
        if not line:
            continue
        _sys, _comp, name, value, typ = line.split()
        out.append((name, float(value), int(typ)))
    return out


def _decode(msg, typ):
    if typ == mavutil.mavlink.MAV_PARAM_TYPE_INT32:
        return struct.unpack("<i", struct.pack("<f", msg.param_value))[0]
    return msg.param_value


def _encode(value, typ):
    if typ == mavutil.mavlink.MAV_PARAM_TYPE_INT32:   # PX4 uses bytewise encoding
        return struct.unpack("<f", struct.pack("<i", int(value)))[0]
    return float(value)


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
    ap.add_argument("--url", default="udpin:0.0.0.0:14540")
    ap.add_argument("--check-only", action="store_true")
    a = ap.parse_args(argv)
    m = mavutil.mavlink_connection(a.url, source_system=246)
    if m.wait_heartbeat(timeout=30) is None:
        raise SystemExit("no heartbeat")
    bad = 0
    for name, value, typ in parse_params(a.file):
        cur = read_param(m, name)
        if cur is None:
            print(f"MISSING   {name}")
            bad += 1
            continue
        if not a.check_only:
            for _ in range(3):
                m.mav.param_set_send(m.target_system, m.target_component, name.encode(),
                                     _encode(value, typ), typ)
                cur = read_param(m, name)
                if cur is not None and abs(_decode(cur, typ) - value) < 1e-4:
                    break
        got = _decode(cur, typ)
        ok = abs(got - value) < 1e-4
        bad += not ok
        print(f"{'OK' if ok else 'MISMATCH':9} {name} = {got} (file {value:g})")
    print(f"{bad} problem(s)")
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
