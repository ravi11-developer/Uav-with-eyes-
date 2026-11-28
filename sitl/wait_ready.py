"""Wait until ArduCopter SITL is ready to arm: heartbeat, SYS_STATUS reports the pre-arm checks healthy,
and EKF_STATUS_REPORT has an absolute horizontal position (GUIDED arming needs it: "Need Position Estimate").
While waiting it streams a 1 cm downward DISTANCE_SENSOR, standing in for the Pi's vision clearance (the
MAVLink range finder RNGFND1_TYPE 10 fails pre-arm with "No Data" until something sends it).

    python -m sitl.wait_ready [--url tcp:127.0.0.1:5760] [--timeout 120]
Exit code 0 when ready, 1 on timeout (prints the last PreArm messages).
"""
from __future__ import annotations

import argparse
import time

from pymavlink import mavutil

PREARM = mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK
POS_OK = mavutil.mavlink.EKF_POS_HORIZ_ABS
CONST_POS = mavutil.mavlink.EKF_CONST_POS_MODE


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="tcp:127.0.0.1:5760")
    ap.add_argument("--timeout", type=float, default=120.0)
    a = ap.parse_args(argv)
    t_end = time.time() + a.timeout
    m = None
    while m is None and time.time() < t_end:
        try:
            m = mavutil.mavlink_connection(a.url, source_system=247, autoreconnect=True)
        except OSError:
            time.sleep(1.0)                  # SITL not listening yet
    if m is None or m.wait_heartbeat(timeout=max(1.0, t_end - time.time())) is None:
        print("no heartbeat")
        return 1
    # SITL's serial0 streams nothing until asked (MAVProxy normally does this).
    m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                            0, mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS, 500_000, 0, 0, 0, 0, 0)
    m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                            0, mavutil.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 500_000, 0, 0, 0, 0, 0)
    last = []
    prearm = pos = False
    t_range = 0.0
    while time.time() < t_end:
        if time.time() - t_range > 0.1:
            t_range = time.time()
            m.mav.distance_sensor_send(0, 1, 100, 1, mavutil.mavlink.MAV_DISTANCE_SENSOR_UNKNOWN, 0,
                                       mavutil.mavlink.MAV_SENSOR_ROTATION_PITCH_270, 1)
        msg = m.recv_match(type=["SYS_STATUS", "STATUSTEXT", "EKF_STATUS_REPORT"], blocking=True, timeout=0.1)
        if msg is None:
            continue
        typ = msg.get_type()
        if typ == "STATUSTEXT":
            last = (last + [msg.text])[-5:]
        elif typ == "SYS_STATUS":
            prearm = bool(msg.onboard_control_sensors_present & PREARM and msg.onboard_control_sensors_health & PREARM)
        else:
            pos = bool(msg.flags & POS_OK) and not msg.flags & CONST_POS
        if prearm and pos:
            print("ArduCopter ready")
            m.close()
            return 0
    print("not ready in time; last messages:", *last, sep="\n  ")
    m.close()
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
