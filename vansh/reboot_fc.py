#!/usr/bin/env python3
"""Reboot the Pixhawk over MAVLink (refused by ArduPilot while armed):  python3 vansh/reboot_fc.py /dev/serial0,115200"""
import sys
from pymavlink import mavutil
m = mavutil.mavlink_connection(sys.argv[1], source_system=247)
hb = m.wait_heartbeat(timeout=10)
if hb is None:
    sys.exit("no heartbeat")
if hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
    sys.exit("ARMED: not rebooting")
m.mav.command_long_send(m.target_system, m.target_component,
                        mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 0, 1, 0, 0, 0, 0, 0, 0)
ack = m.recv_match(type="COMMAND_ACK", blocking=True, timeout=3)
print("reboot", "accepted" if ack and ack.result == 0 else f"ack {ack}")
