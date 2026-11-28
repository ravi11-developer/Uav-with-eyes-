"""MicoAir MTF-01 via the Pi (the only allowed wiring with ArduPilot, see ardupilot/PARAMS_NOTES.md).

The MTF-01 (MAVLink output, 115200) sends optical flow and DISTANCE_SENSOR.
Brief rule: its ToF must never be used for control. ArduPilot's MAVLink rangefinder driver
(RNGFND1_TYPE=10) takes every DISTANCE_SENSOR it receives, so the MTF-01 must not be wired to the
Pixhawk: on a Pi UART this forwarder passes only the flow on and keeps the ToF as logged ground truth.

ArduPilot's MAVLink flow driver (FLOW_TYPE=5) reads OPTICAL_FLOW (msg 100) and uses flow_rate_x/y
(rad/s). The MTF-01's "PX4" output mode (OPTICAL_FLOW_RAD, integrated angles) is converted to rates; its
ArduPilot output (OPTICAL_FLOW) is passed through. Either way ground_distance is blanked (-1).

    fwd = Mtf01Forwarder("/dev/ttyAMA2,115200", bridge.m)   # Pi 5: dtoverlay=uart2-pi5
    fwd.start(); ...; fwd.latest_tof()                       # (t, metres) or None
"""
from __future__ import annotations

import os
import threading
import time

os.environ.setdefault("MAVLINK20", "1")   # MAVLink 2: extension fields (flow_rate_x/y, signal_quality)
from pymavlink import mavutil  # noqa: E402

FLOW_RAD = "OPTICAL_FLOW_RAD"
FLOW = "OPTICAL_FLOW"
TOF = "DISTANCE_SENSOR"


class Mtf01Forwarder:
    def __init__(self, url: str, out, log_path: str | None = None):
        """url: MTF-01 port ('/dev/ttyAMA2,115200' or 'udpin:...' in tests).
        out: pymavlink connection to ArduPilot (MavlinkBridge.m)."""
        dev, _, baud = url.partition(",")
        self.src = mavutil.mavlink_connection(dev, baud=int(baud) if baud else 115200, source_system=1,
                                              source_component=mavutil.mavlink.MAV_COMP_ID_PERIPHERAL)
        self.out = out
        self.forwarded = 0
        self.tof_count = 0
        self._tof = None
        self._lock = threading.Lock()
        self._log = open(log_path, "a") if log_path else None
        self._running = False
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self._running = True
        self._thread.start()
        return self

    def stop(self):
        self._running = False
        self._thread.join(timeout=1.0)
        if self._log:
            self._log.close()
        self.src.close()

    def latest_tof(self):
        with self._lock:
            return self._tof

    def handle(self, msg):
        typ = msg.get_type()
        if typ == FLOW_RAD:
            if msg.integration_time_us <= 0:
                return
            dt = msg.integration_time_us * 1e-6
            self._send_flow(msg.time_usec, msg.sensor_id, msg.quality,
                            msg.integrated_x / dt, msg.integrated_y / dt)
        elif typ == FLOW:
            self._send_flow(msg.time_usec, msg.sensor_id, msg.quality,
                            getattr(msg, "flow_rate_x", 0.0), getattr(msg, "flow_rate_y", 0.0),
                            msg.flow_x, msg.flow_y, msg.flow_comp_m_x, msg.flow_comp_m_y)
        elif typ == TOF:
            t = time.monotonic()
            d = msg.current_distance / 100.0
            with self._lock:
                self._tof = (t, d)
            self.tof_count += 1
            if self._log:
                self._log.write(f"{t:.4f},{d:.3f},{getattr(msg, 'signal_quality', -1)}\n")

    def _send_flow(self, time_usec, sensor_id, quality, rate_x, rate_y, flow_x=0, flow_y=0, comp_x=0.0, comp_y=0.0):
        # ground_distance -1: ArduPilot must not see the MTF-01 range (its height above ground for the
        # flow scaling comes from RNGFND1 = the Pi's vision DISTANCE_SENSOR).
        self.out.mav.optical_flow_send(time_usec, sensor_id, flow_x, flow_y, comp_x, comp_y, quality, -1.0,
                                       flow_rate_x=rate_x, flow_rate_y=rate_y)
        self.forwarded += 1

    def _run(self):
        while self._running:
            msg = self.src.recv_match(type=[FLOW_RAD, FLOW, TOF], blocking=True, timeout=0.5)
            if msg is not None:
                self.handle(msg)
