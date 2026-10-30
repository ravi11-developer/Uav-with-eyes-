"""MicoAir MTF-01 via the Pi (wiring option B, px4/PARAMS_NOTES.md).

The MTF-01 (MAVLink output, 115200) sends OPTICAL_FLOW_RAD and DISTANCE_SENSOR.
Brief rule: its ToF must never be used for control. Wiring it to a Pi UART instead of
the Pixhawk makes that structural: this forwarder passes only OPTICAL_FLOW_RAD on to
PX4 and keeps the ToF as logged ground truth.

    fwd = Mtf01Forwarder("/dev/ttyAMA2,115200", bridge.m)   # Pi 5: dtoverlay=uart2-pi5
    fwd.start(); ...; fwd.latest_tof()                       # (t, metres) or None
"""
from __future__ import annotations

import os
import threading
import time

os.environ.setdefault("MAVLINK20", "1")   # PX4 speaks MAVLink 2; extension fields (signal_quality) need it
from pymavlink import mavutil  # noqa: E402

FORWARD = "OPTICAL_FLOW_RAD"
TOF = "DISTANCE_SENSOR"


class Mtf01Forwarder:
    def __init__(self, url: str, out, log_path: str | None = None):
        """url: MTF-01 port ('/dev/ttyAMA2,115200' or 'udpin:...' in tests).
        out: pymavlink connection to PX4 (MavlinkBridge.m)."""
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
        if typ == FORWARD:
            self.out.mav.optical_flow_rad_send(
                msg.time_usec, msg.sensor_id, msg.integration_time_us, msg.integrated_x, msg.integrated_y,
                msg.integrated_xgyro, msg.integrated_ygyro, msg.integrated_zgyro, msg.temperature,
                msg.quality, msg.time_delta_distance_us, -1.0)   # distance -1: PX4 must not use the MTF-01 range
            self.forwarded += 1
        elif typ == TOF:
            t = time.monotonic()
            d = msg.current_distance / 100.0
            with self._lock:
                self._tof = (t, d)
            self.tof_count += 1
            if self._log:
                self._log.write(f"{t:.4f},{d:.3f},{getattr(msg, 'signal_quality', -1)}\n")

    def _run(self):
        while self._running:
            msg = self.src.recv_match(type=[FORWARD, TOF], blocking=True, timeout=0.5)
            if msg is not None:
                self.handle(msg)
