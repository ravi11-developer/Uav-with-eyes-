"""B5: Kalman filter + outlier rejection + "vision valid" flag.

Written by Claude A (Claude B had no repo access overnight; see Night log #20).

The filter tracks the **gear height in the terrain-map frame** (constant-velocity model), not the
clearance: clearance jumps by design at every box edge, while the drone's height moves smoothly.
Filtered clearance = filtered height - mapped surface under the footprint, and the clearance rate
is the height rate, so the controller's D term does not kick at box edges.
"""
from __future__ import annotations

import math

import numpy as np


class HeightFilter:
    def __init__(self, accel_std: float = 1.0, meas_std: float = 0.003, gate_sigma: float = 4.0,
                 max_rejects: int = 5, timeout_s: float = 0.5):
        """accel_std: process noise (m/s^2, white acceleration). meas_std: registered-height noise.
        A measurement whose innovation exceeds gate_sigma is rejected; after max_rejects in a row
        the filter re-initialises on the measurement (it was the filter that was wrong).
        valid is False when nothing was accepted for timeout_s."""
        self.q, self.r = accel_std ** 2, meas_std ** 2
        self.gate, self.max_rejects, self.timeout = gate_sigma, max_rejects, timeout_s
        self.x = None                      # [height, rate]
        self.P = None
        self.t = None
        self.t_accept = None
        self.rejects = 0
        self.rejected_total = 0

    def _init(self, t, z):
        self.x = np.array([z, 0.0])
        self.P = np.diag([self.r, 0.25])
        self.t = self.t_accept = t
        self.rejects = 0

    def predict(self, t):
        if self.x is None or t <= self.t:
            return
        dt = t - self.t
        F = np.array([[1, dt], [0, 1]])
        Q = self.q * np.array([[dt ** 4 / 4, dt ** 3 / 2], [dt ** 3 / 2, dt ** 2]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        self.t = t

    def update(self, t: float, z: float | None):
        """z: measured gear height (map frame) or None when vision gave nothing. Returns (h, rate, valid)."""
        if z is not None and math.isfinite(z):
            if self.x is None:
                self._init(t, z)
            else:
                self.predict(t)
                S = self.P[0, 0] + self.r
                innov = z - self.x[0]
                if innov ** 2 > self.gate ** 2 * S:
                    self.rejects += 1
                    self.rejected_total += 1
                    if self.rejects >= self.max_rejects:
                        self._init(t, z)
                else:
                    K = self.P[:, 0] / S
                    self.x = self.x + K * innov
                    self.P = self.P - np.outer(K, self.P[0, :])
                    self.t_accept = t
                    self.rejects = 0
        elif self.x is not None:
            self.predict(t)
        if self.x is None:
            return math.nan, 0.0, False
        valid = (t - self.t_accept) <= self.timeout
        return float(self.x[0]), float(self.x[1]), valid
