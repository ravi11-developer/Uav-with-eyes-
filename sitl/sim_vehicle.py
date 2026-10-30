"""Fast Python vehicle model for closed-loop tests without PX4.

Velocity setpoints are tracked with a first-order lag (like PX4's velocity loop),
plus a drifting vertical-velocity bias (PX4's baro EKF) and a small random height wobble. Time is simulated, so a full course takes
well under a second of CPU.
"""
from __future__ import annotations

import numpy as np

from clearance_sources.base import ClearanceEstimate


class SimVehicle:
    def __init__(self, dt: float = 0.05, tau_xy: float = 0.4, tau_z: float = 0.3,
                 wobble_m: float = 0.003, seed: int = 1, start_x: float = 0.0,
                 vz_bias_std: float = 0.04, vz_bias_tau: float = 10.0, attitude_wobble_deg: float = 0.0):
        self.dt, self.tau_xy, self.tau_z, self.wobble = dt, tau_xy, tau_z, wobble_m
        self.rng = np.random.default_rng(seed)
        self.t = 0.0
        self.p = np.array([start_x, 0.0, 0.0])
        self.v = np.zeros(3)
        self.cmd = np.zeros(3)
        self._armed = False
        self._offboard = False
        self._landing = False
        self.pilot_takeover_at = None       # sim time at which RC override happens
        self.distance_msgs = 0
        # PX4 tracks vz against its baro EKF, which drifts: model the true-vs-commanded vz error
        # as an Ornstein-Uhlenbeck process (SITL measured up to +-6.6 cm/s).
        self.vz_bias_std, self.vz_bias_tau = vz_bias_std, vz_bias_tau
        self.wobble_rad = np.radians(attitude_wobble_deg)   # roll/pitch wobble (vibration, gusts)
        self._rp = np.zeros(2)
        self.vz_bias = float(self.rng.normal(0, vz_bias_std)) if vz_bias_std > 0 else 0.0

    # Vehicle interface
    def time(self): return self.t
    def attitude_rpy(self):
        return (float(self._rp[0]), float(-self.v[0] * 0.05 + self._rp[1]), 0.0)
    def position_ned(self): return tuple(float(a) for a in self.p)
    def armed(self): return self._armed
    def in_offboard(self): return self._offboard
    def arm(self): self._armed = True
    def start_offboard(self): self._offboard = True
    def send_velocity_ned(self, vx, vy, vz): self.cmd = np.array([vx, vy, vz])
    def send_distance_sensor(self, est: ClearanceEstimate): self.distance_msgs += 1
    def land(self):
        self._landing = True
        self._offboard = False                # PX4 switches to AUTO.LAND

    def in_land_mode(self): return self._landing

    def step(self):
        if self._landing:
            self.cmd = np.array([0.0, 0.0, 0.3])
        if self.vz_bias_std > 0:
            self.vz_bias += (-self.vz_bias / self.vz_bias_tau * self.dt
                             + self.vz_bias_std * np.sqrt(2 * self.dt / self.vz_bias_tau) * self.rng.normal())
        target = self.cmd + np.array([0.0, 0.0, self.vz_bias if self._armed and not self._landing else 0.0])
        a = np.array([self.dt / self.tau_xy] * 2 + [self.dt / self.tau_z])
        self.v += a * (target - self.v)
        self.p += self.v * self.dt
        self.p[2] += self.rng.normal(0, self.wobble) * np.sqrt(self.dt)
        if self.p[2] > 0:                     # floor (home ground) at z = 0
            self.p[2] = 0.0
            self.v[2] = min(self.v[2], 0.0)
            if self._landing:
                self._armed = False
        if self.wobble_rad > 0:                  # slow random roll/pitch (time constant ~0.5 s)
            self._rp += -self._rp * self.dt / 0.5 + self.wobble_rad * np.sqrt(self.dt) * self.rng.normal(size=2)
        self.t += self.dt
        if self.pilot_takeover_at is not None and self.t >= self.pilot_takeover_at:
            self._offboard = False            # pilot flips to Position: hover in place
            self._landing = False
            self.cmd = np.zeros(3)
