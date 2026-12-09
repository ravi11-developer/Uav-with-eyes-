#!/usr/bin/env python3
"""Show the transmitter's throttle, SwA (motor stop) and SwC (flight mode) as the Pixhawk sees them, live.

    .venv/bin/python tools/rc_switches.py            # Ctrl+C to stop
Never arms, sends nothing to the motors.
"""
import sys
import time

from pymavlink import mavutil

url = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0,115200"
m = mavutil.mavlink_connection(url, source_system=247)
if m.wait_heartbeat(timeout=10) is None:
    sys.exit("no heartbeat from the Pixhawk")
m.mav.request_data_stream_send(m.target_system, m.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 5, 1)


def swa(pwm):            # RC5_OPTION 31 = motor emergency stop: high = STOP
    return "STOP (motors cannot spin)" if pwm > 1700 else "RUN  (motors allowed)" if pwm < 1300 else "?"


def swc(pwm):            # FLTMODE_CH 6: 1-2 Stabilize, 3-5 Loiter, 6 Guided
    return "STABILIZE" if pwm <= 1360 else "LOITER" if pwm < 1750 else "GUIDED"


last = 0.0
while True:
    r = m.recv_match(type="RC_CHANNELS", blocking=True, timeout=3)
    if r is None:
        print("no RC data: transmitter off?")
        continue
    if time.monotonic() - last >= 0.5:
        last = time.monotonic()
        thr = max(0, min(100, (r.chan3_raw - 1000) / 10))
        print(f"throttle {thr:3.0f} %  | SwA ch5 {r.chan5_raw}: {swa(r.chan5_raw):26s} | "
              f"SwC ch6 {r.chan6_raw}: {swc(r.chan6_raw)}", flush=True)
