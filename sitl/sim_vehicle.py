"""Fast Python vehicle model for closed-loop tests without ArduPilot SITL.

Velocity setpoints are tracked with a first-order lag (like ArduCopter's GUIDED velocity loop),
plus a drifting vertical-velocity bias (the autopilot's baro EKF) and a small random height wobble.
Take-off behaves like ArduCopter GUIDED (measured in SITL): NAV_TAKEOFF spools the motors for
spool_s, then climbs to the take-off height; a velocity setpoint before lift-off cancels the
take-off (the drone stays on the ground), one after lift-off takes over. Time is simulated, so a full course takes
well under a second of CPU.
"""
from __future__ import annotations

import numpy as np

from clearance_sources.base import ClearanceEstimate


class SimVehicle:
    def __init__(self, dt: float = 0.05, tau_xy: float = 0.4, tau_z: float = 0.35,
                 wobble_m: float = 0.003, seed: int = 1, start_x: float = 0.0,
                 vz_bias_std: float = 0.04, vz_bias_tau: float = 10.0, attitude_wobble_deg: float = 0.0,
                 spool_s: float = 2.5, takeoff_speed_mps: float = 0.5):
        self.dt, self.tau_xy, self.tau_z, self.wobble = dt, tau_xy, tau_z, wobble_m
        self.rng = np.random.default_rng(seed)
        self.t = 0.0
        self.p = np.array([start_x, 0.0, 0.0])
        self.v = np.zeros(3)
        self.cmd = np.zeros(3)
        self._armed = False
        self._guided = False
        self._landing = False
        self.spool_s, self.takeoff_speed = spool_s, takeoff_speed_mps
        self._takeoff_alt = None            # active NAV_TAKEOFF target (m above the start)
        self._takeoff_t = None
        self._flying = False                # lifted off (GUIDED setpoints are ignored on the ground)
        self.pilot_takeover_at = None       # sim time at which RC override happens
        self.distance_msgs = 0
        # The autopilot tracks vz against its baro EKF, which drifts: model the true-vs-commanded vz error
        # as an Ornstein-Uhlenbeck process. ArduCopter SITL (2026-11-28): tau_z 0.35 s, drift ~0.8 cm/s after
        # take-off and +-0.3 cm/s later. The default sigma (4 cm/s, PX4 SITL had up to 6.6 cm/s) is kept as a
        # conservative stand-in for real baro drift and ground effect.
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
    def in_guided(self): return self._guided
    def arm(self): self._armed = True
    def start_guided(self): self._guided = True

    def takeoff(self, alt_m):
        if self._armed and not self._flying:
            self._takeoff_alt, self._takeoff_t = alt_m, self.t

    def send_velocity_ned(self, vx, vy, vz):
        self._takeoff_alt = None              # any setpoint ends the take-off (cancels it if still landed)
        self.cmd = np.array([vx, vy, vz]) if self._flying else np.zeros(3)
    def send_distance_sensor(self, est: ClearanceEstimate): self.distance_msgs += 1
    def land(self):
        self._landing = True
        self._guided = False                  # ArduCopter switches to LAND mode
        self._takeoff_alt = None

    def in_land_mode(self): return self._landing
    def landed(self): return self._armed and not self._flying

    def step(self):
        if self._landing:
            self.cmd = np.array([0.0, 0.0, 0.3])
        elif self._takeoff_alt is not None:
            if self.t - self._takeoff_t < self.spool_s:
                self.cmd = np.zeros(3)
            else:                             # position-controlled climb to the take-off height
                self._flying = True
                self.cmd = np.array([0.0, 0.0, float(np.clip(2.0 * (-self._takeoff_alt - self.p[2]),
                                                             -self.takeoff_speed, self.takeoff_speed))])
        if self.vz_bias_std > 0:
            self.vz_bias += (-self.vz_bias / self.vz_bias_tau * self.dt
                             + self.vz_bias_std * np.sqrt(2 * self.dt / self.vz_bias_tau) * self.rng.normal())
        # The bias is a velocity-tracking error (GUIDED velocity setpoints vs the drifting baro EKF). The take-off
        # climb is ArduPilot's own closed-loop height control, so it reaches the take-off height without it.
        airborne = self._armed and self._flying and not self._landing and self._takeoff_alt is None
        target = self.cmd + np.array([0.0, 0.0, self.vz_bias if airborne else 0.0])
        a = np.array([self.dt / self.tau_xy] * 2 + [self.dt / self.tau_z])
        self.v += a * (target - self.v)
        self.p += self.v * self.dt
        self.p[2] += self.rng.normal(0, self.wobble) * np.sqrt(self.dt)
        if self.p[2] > 0:                     # floor (home ground) at z = 0
            self.p[2] = 0.0
            self.v[2] = min(self.v[2], 0.0)
            if self._landing:
                self._armed = False
            if self._takeoff_alt is None:
                self._flying = False          # ArduCopter's land detector: on the ground, setpoints ignored
        if self.wobble_rad > 0:                  # slow random roll/pitch (time constant ~0.5 s)
            self._rp += -self._rp * self.dt / 0.5 + self.wobble_rad * np.sqrt(self.dt) * self.rng.normal(size=2)
        self.t += self.dt
        if self.pilot_takeover_at is not None and self.t >= self.pilot_takeover_at:
            self._guided = False              # pilot flips to Loiter: hover in place
            self._landing = False
            self._takeoff_alt = None
            self.cmd = np.zeros(3)
