#!/usr/bin/env python3
"""Spin Pixhawk motors one at a time from the terminal (MAV_CMD_DO_MOTOR_TEST) and print vibration + current.

    .venv/bin/python tools/motor_test.py                    # all 4 motors, one after another, 1200 us for 3 s
    .venv/bin/python tools/motor_test.py --motor 1 --pwm 1300 --seconds 4

Motor numbers are the Pixhawk outputs (= M1..M4 / C1..C4 in the logs, quad X):
    1 front-right (CCW)   2 rear-left (CCW)   3 front-left (CW)   4 rear-right (CW)

Needs: drone DISARMED, battery plugged in, the RC5 motor E-stop switch LOW.
Props on = the drone will push/tilt: hold it down or remove the props.
"""
from __future__ import annotations

import argparse
import os
import statistics as st
import time

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402

NAMES = {1: "front-right CCW", 2: "rear-left CCW", 3: "front-left CW", 4: "rear-right CW"}


def test_motor(m, motor: int, pwm: int, seconds: float):
    m.mav.command_long_send(m.target_system, 1, mavutil.mavlink.MAV_CMD_DO_MOTOR_TEST, 0,
                            motor, mavutil.mavlink.MOTOR_TEST_THROTTLE_PWM, pwm, seconds,
                            1, mavutil.mavlink.MOTOR_TEST_ORDER_BOARD, 0)
    vib, cur, t0, ack = [], [], time.time(), None
    while time.time() - t0 < seconds + 1.0:
        r = m.recv_match(type=["COMMAND_ACK", "VIBRATION", "BATTERY_STATUS", "SYS_STATUS", "STATUSTEXT"],
                         blocking=True, timeout=0.5)
        if r is None:
            continue
        ty = r.get_type()
        if ty == "COMMAND_ACK" and r.command == mavutil.mavlink.MAV_CMD_DO_MOTOR_TEST:
            ack = r.result
        elif ty == "STATUSTEXT":
            print("   FC:", r.text)
        elif ty == "VIBRATION" and 0.8 < time.time() - t0 < seconds:   # skip spin-up
            vib.append((r.vibration_x, r.vibration_y, r.vibration_z))
        elif ty == "SYS_STATUS" and r.current_battery >= 0 and 0.8 < time.time() - t0 < seconds:
            cur.append(r.current_battery / 100.0)
    if ack not in (None, mavutil.mavlink.MAV_RESULT_ACCEPTED):
        print(f"M{motor}: REFUSED (ack {ack}) - disarmed? E-stop switch low? battery in?")
        return
    if vib:
        vx, vy, vz = (st.mean(v[i] for v in vib) for i in range(3))
        print(f"M{motor} {NAMES[motor]:16s} {pwm} us: vibe x/y/z {vx:5.2f} {vy:5.2f} {vz:5.2f}"
              f"   current {st.mean(cur) if cur else float('nan'):4.1f} A")
    else:
        print(f"M{motor}: no VIBRATION data received")


def main():
    ap = argparse.ArgumentParser(description="Pixhawk motor test, one motor at a time.")
    ap.add_argument("--url", default="/dev/ttyACM0,115200")
    ap.add_argument("--motor", type=int, choices=[1, 2, 3, 4], help="one motor (default: all four in turn)")
    ap.add_argument("--pwm", type=int, default=1200, help="PWM to spin at (1100-1400, default 1200)")
    ap.add_argument("--seconds", type=float, default=3.0)
    a = ap.parse_args()
    if not 1050 <= a.pwm <= 1400:
        raise SystemExit("keep --pwm between 1050 and 1400 for a bench test")
    m = mavutil.mavlink_connection(a.url, source_system=247)
    hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=20)
    while hb is not None and hb.get_srcComponent() != 1:
        hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=5)
    if hb is None:
        raise SystemExit(f"no heartbeat on {a.url}")
    if hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
        raise SystemExit("drone is ARMED - not testing")
    m.target_system = hb.get_srcSystem()
    m.mav.request_data_stream_send(m.target_system, 1, mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)
    for mot in ([a.motor] if a.motor else [1, 2, 3, 4]):
        test_motor(m, mot, a.pwm, a.seconds)
        time.sleep(1.0)


if __name__ == "__main__":
    main()
