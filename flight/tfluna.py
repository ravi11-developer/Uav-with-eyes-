"""Benewake TF-Luna (single-point LiDAR) on a Pi UART: LOGGED ONLY, never used for control.

The brief forbids a downward ToF/LiDAR as the primary terrain-distance measurement, and the TF-Luna's datasheet
limits (A05: 0.2-8 m, +-6 cm at 0.2-3 m, 1 cm resolution) make it a rough cross-check of the vision clearance,
mostly in 20 cm mode (at 10 cm clearance it sits at its 0.2 m minimum). Wiring (Pi 4, pi/setup_pi.sh): TF-Luna
TX -> pin 29 (GPIO5, UART3 RX), RX -> pin 7 (GPIO4), 5 V and GND from the UBEC; /dev/ttyAMA3 (or ttyAMA1), 115200.

Serial frame (9 bytes): 0x59 0x59 Dist_L Dist_H Amp_L Amp_H Temp_L Temp_H Checksum (low byte of the sum of the
first 8). Dist in cm; the reading is unreliable when Amp < 100 or Amp == 65535.
"""
from __future__ import annotations

import csv
import math
import threading
import time
from pathlib import Path

import numpy as np

MIN_RANGE_M = 0.20
MOUNT_ABOVE_GEAR_M = 0.10        # lens height above the skid bottom (measure on the drone)


def parse_frames(buf: bytearray):
    """Pop every complete frame from buf. Returns [(dist_m or nan, amp)]."""
    out = []
    while len(buf) >= 9:
        i = buf.find(b"\x59\x59")
        if i < 0:
            del buf[:-1]
            break
        if i:
            del buf[:i]
            continue
        if len(buf) < 9:
            break
        f = bytes(buf[:9])
        if sum(f[:8]) & 0xFF != f[8]:
            del buf[:1]
            continue
        del buf[:9]
        dist = f[2] | f[3] << 8
        amp = f[4] | f[5] << 8
        ok = 100 <= amp < 65535 and dist > 0
        out.append((dist / 100.0 if ok and dist / 100.0 >= MIN_RANGE_M else math.nan, amp))
    return out


class TFLunaLogger:
    """Background reader: latest() -> (t, dist_m); every reading goes to a CSV next to the flight log."""

    def __init__(self, port: str, log_path: str | None = None, baud: int = 115200):
        import serial
        dev, _, b = port.partition(",")
        self.ser = serial.Serial(dev, int(b or baud), timeout=0.1)
        self.log_path = log_path
        self._latest = (0.0, math.nan)
        self._run = False

    def latest(self):
        return self._latest

    def _loop(self):
        buf = bytearray()
        fh = open(self.log_path, "w", newline="") if self.log_path else None
        w = csv.writer(fh) if fh else None
        if w:
            w.writerow(["t", "dist_m", "amp"])
        try:
            while self._run:
                buf += self.ser.read(64)
                for dist, amp in parse_frames(buf):
                    t = time.monotonic()
                    self._latest = (t, dist)
                    if w:
                        w.writerow([f"{t:.3f}", f"{dist:.3f}", amp])
        finally:
            if fh:
                fh.close()

    def start(self):
        self._run = True
        threading.Thread(target=self._loop, daemon=True).start()

    def stop(self):
        self._run = False


class SimTFLuna:
    """SITL stand-in: distance straight down from the lens to the terrain under the drone centre, with the
    datasheet's behaviour: nothing below 0.2 m, 1 cm steps, +-6 cm accuracy (a fixed per-unit bias plus noise)."""

    def __init__(self, terrain, mount_m: float = MOUNT_ABOVE_GEAR_M, seed: int = 0):
        rng = np.random.default_rng(seed + 1000)
        self.terrain, self.mount = terrain, mount_m
        self.bias = float(rng.uniform(-0.03, 0.03))
        self.rng = rng

    def read(self, true_pose) -> float:
        x, _, z = true_pose[:3]
        d = -z + self.mount - self.terrain.height(x)
        if d < MIN_RANGE_M:
            return math.nan
        return round(d + self.bias + float(self.rng.normal(0.0, 0.02)), 2)

    def clearance(self, dist_m: float) -> float:
        return dist_m - self.mount
