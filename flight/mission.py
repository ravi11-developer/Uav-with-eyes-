"""A4: mission state machine + failsafes.

TAKEOFF -> CLIMB -> FOLLOW -> END -> LAND -> DONE  (ABORT on RC override / link loss)

Failsafes:
- vision lost (no valid estimate for vision_timeout_s): hover (zero velocity);
  if still lost after 4x the timeout, land.
- below failsafe floor: handled by the controller (stop + climb at max rate).
- MAVLink link lost: ArduPilot itself (GUID_TIMEOUT, FS_GCS_ENABLE, FS_THR_ENABLE, see ardupilot/).
- RC override (pilot flips the mode switch out of GUIDED): mission stops sending and ends as ABORT.

The vehicle object is anything with the Vehicle interface below: flight/bridge.py
(real ArduCopter / SITL over MAVLink) or sitl/sim_vehicle.py (fast Python model for tests).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Protocol

from clearance_sources.base import ClearanceEstimate, ClearanceSource

from .controller import ClearanceController


class Vehicle(Protocol):
    def time(self) -> float: ...
    def attitude_rpy(self) -> tuple[float, float, float]: ...
    def position_ned(self) -> tuple[float, float, float]: ...
    def armed(self) -> bool: ...
    def in_guided(self) -> bool: ...
    def arm(self) -> None: ...
    def start_guided(self) -> None: ...
    def takeoff(self, alt_m: float) -> None: ...   # GUIDED take-off (MAV_CMD_NAV_TAKEOFF), height above arming
    def send_velocity_ned(self, vx: float, vy: float, vz: float) -> None: ...
    def send_distance_sensor(self, est: ClearanceEstimate) -> None: ...
    def land(self) -> None: ...
    def in_land_mode(self) -> bool: ...
    def landed(self) -> bool: ...       # autopilot's land detector: on the ground (setpoints are ignored)
    def step(self) -> None: ...          # wait one control period (real time or sim time)


@dataclass
class LogRow:
    t: float
    state: str
    phase: str
    x: float
    z: float
    clearance_m: float
    valid: bool
    target_m: float
    vx: float
    vz: float
    y: float = 0.0          # cross-track position (course frame, + right)
    vy: float = 0.0
    bias_up: float = 0.0    # controller's estimate of the autopilot's extra climb rate (m/s, + = up)


@dataclass
class Mission:
    cfg: dict
    vehicle: Vehicle
    source: ClearanceSource
    course_end_x: float = 6.2
    takeoff_clearance_m: float = 0.04       # lift-off detected above this
    takeoff_min_m: float = 0.15             # NAV_TAKEOFF height: setpoint + 5 cm, within [min, max]
    takeoff_timeout_s: float = 20.0
    takeoff_max_height_m: float = 0.40      # blind climb limit (no valid vision yet): then hover until timeout
    settle_height_m: float = 0.08           # low setpoints: hover here first while the vz-bias observer converges
    settle_s: float = 2.0
    hold_gain: float = 1.0                  # position hold (1/s) on the course line
    hold_max_mps: float = 0.15
    max_time_s: float = 300.0
    pilot_starts: bool = False              # real drone: pilot arms + flips to GUIDED on the RC
    state: str = "TAKEOFF"
    log: list[LogRow] = field(default_factory=list)
    events: list[str] = field(default_factory=list)

    def __post_init__(self):
        self.ctrl = ClearanceController(self.cfg)
        self.dt = 1.0 / self.cfg["rate_hz"]
        self.timeout = self.cfg["vision_timeout_s"]
        self._last_valid_t = None
        self._t0 = None
        self._land_t = None
        self._takeoff_sent = False
        self._landed_t = None
        self.takeoff_alt_m = min(self.takeoff_max_height_m, max(self.takeoff_min_m, self.cfg["setpoint_m"] + 0.05))
        self._land_confirmed = False
        self._x_hold = None
        self._climb_t = None

    def _event(self, t, msg):
        self.events.append(f"{t - (self._t0 if self._t0 is not None else t):7.2f}s {msg}")

    def run(self) -> str:
        v = self.vehicle
        if self.pilot_starts:
            # Stream the clearance (no setpoints: ArduPilot does not need them) until the pilot arms
            # and selects GUIDED.
            while not (v.armed() and v.in_guided()):
                v.send_distance_sensor(self.source.update(v.attitude_rpy(), v.position_ned()))
                v.step()
            self._event(v.time(), "pilot armed + GUIDED -> TAKEOFF")
        else:
            # Autonomous start (SITL, tests): stream the clearance for 1 s first, as the drone does from boot.
            # ArduPilot's MAVLink range finder fails pre-arm ("Rangefinder 1: No Data") without it.
            for _ in range(int(self.cfg["rate_hz"])):
                v.send_distance_sensor(self.source.update(v.attitude_rpy(), v.position_ned()))
                v.step()
            v.start_guided()
            v.arm()
        self._t0 = v.time()
        while self.state not in ("DONE", "ABORT"):
            self.tick()
            v.step()
        return self.state

    def tick(self):
        v = self.vehicle
        t = v.time()
        pos = v.position_ned()
        est = self.source.update(v.attitude_rpy(), pos)
        v.send_distance_sensor(est)
        if est.valid:
            self._last_valid_t = t
        lost_for = math.inf if self._last_valid_t is None else t - self._last_valid_t

        if self.state in ("TAKEOFF", "CLIMB", "FOLLOW", "END") and not v.in_guided():
            self._event(t, "pilot left GUIDED (RC override) -> ABORT")
            self.state = "ABORT"
            return
        if self.state == "LAND" and v.armed() and not v.in_land_mode():
            # LAND is sent only until ArduPilot confirms it. Any other mode after that means the pilot
            # switched modes to take over: never force LAND back on them.
            if self._land_confirmed:
                self._event(t, "pilot left LAND (RC override) -> ABORT")
                self.state = "ABORT"
                return
            if self._land_t is not None and t - self._land_t > 3.0:
                self._event(t, "ArduPilot did not enter LAND in 3 s -> ABORT (pilot: land manually)")
                self.state = "ABORT"
                return
        if self.state in ("CLIMB", "FOLLOW", "END") and getattr(v, "landed", lambda: False)():
            # Touched down in flight (a box or the floor): ArduCopter now ignores setpoints, so climbing out is
            # impossible. Land (disarms) instead of leaving the drone armed on the ground.
            self._landed_t = t if self._landed_t is None else self._landed_t
            if t - self._landed_t >= 1.0:
                self._event(t, "touched down (autopilot reports landed) -> LAND")
                self.state = "LAND"
        else:
            self._landed_t = None
        if t - self._t0 > self.max_time_s and self.state not in ("LAND", "DONE"):
            self._event(t, "mission timeout -> LAND")
            self.state = "LAND"

        vx = vz = 0.0
        phase = "-"
        target = self.cfg["setpoint_m"]
        if self.state == "TAKEOFF":
            # ArduCopter GUIDED lifts off only with NAV_TAKEOFF, and a velocity setpoint during the motor
            # spool-up replaces the take-off while still on the ground (SITL). So: take-off command once, no
            # setpoints until the drone is near the take-off height (<= 0.4 m: never a blind climb into the
            # ceiling), then the clearance controller takes over.
            phase = "TAKEOFF"
            if not self._takeoff_sent:
                v.takeoff(self.takeoff_alt_m)
                self._takeoff_sent = True
                self._event(t, f"NAV_TAKEOFF to {self.takeoff_alt_m:.2f} m")
            if (est.valid and est.clearance_m > self.takeoff_clearance_m
                    and -pos[2] > 0.8 * self.takeoff_alt_m):
                self._climb_t = t
                self.state = "CLIMB"
                self._event(t, "airborne -> CLIMB")
            elif t - self._t0 > self.takeoff_timeout_s:
                self._event(t, f"no lift-off / no vision in {self.takeoff_timeout_s:.0f} s -> LAND")
                self.state = "LAND"
        elif self.state in ("CLIMB", "FOLLOW"):
            if lost_for > 4 * self.timeout:
                self._event(t, f"vision lost {lost_for:.1f}s -> LAND")
                self.state = "LAND"
            elif lost_for > self.timeout or not est.valid:
                phase = "VISION_LOST_HOVER"
            elif getattr(v, "position_age", lambda: 0.0)() > self.timeout:
                phase = "POSITION_STALE_HOVER"       # no EKF position: the terrain map has no x
            else:
                # Settle: below settle_height_m the first seconds after lift-off would be flown with an unknown
                # autopilot vz bias (harsh sim: up to 15 cm/s sink) and touched the start pad. Hover higher first.
                settling = (self.state == "CLIMB" and self._climb_t is not None and t - self._climb_t < self.settle_s)
                if self.state == "CLIMB":
                    self.ctrl.sp = max(self.cfg["setpoint_m"], self.settle_height_m) if settling else self.cfg["setpoint_m"]
                cmd = self.ctrl.update(est, self.dt, forward=self.state == "FOLLOW")
                vx, vz, phase, target = cmd.vx, cmd.vz, cmd.phase, cmd.target_m
                if self.state == "CLIMB" and not settling and abs(est.clearance_m - target) < 0.015 and abs(est.rate_mps) < 0.05:
                    self.state = "FOLLOW"
                    self._event(t, "at setpoint -> FOLLOW")
                if self.state == "FOLLOW" and pos[0] >= self.course_end_x:
                    self.state = "END"
                    self._event(t, "course end -> END")
        elif self.state == "END":
            self.state = "LAND"
        elif self.state == "LAND":
            if self._land_t is None:
                self._land_t = t
            if v.in_land_mode():
                self._land_confirmed = True
            elif not self._land_confirmed:
                v.land()                     # (re)send only until ArduPilot confirms LAND
            if not v.armed():
                self.state = "DONE"
                self._event(t, "landed + disarmed -> DONE")
        vy = 0.0
        if self.state in ("CLIMB", "FOLLOW", "END"):     # TAKEOFF: ArduPilot holds position itself
            # Stay on the course line: cross-track hold (y = 0), and along-track hold whenever the
            # controller stops forward motion (take-off, climb, stop-climb-go, vision-lost hover).
            # Without it, wind / estimate drift walks the drone sideways off the boxes.
            vy = max(-self.hold_max_mps, min(self.hold_max_mps, -self.hold_gain * pos[1]))
            if vx == 0.0:
                if self._x_hold is None:
                    self._x_hold = pos[0]
                vx = max(-self.hold_max_mps, min(self.hold_max_mps, -self.hold_gain * (pos[0] - self._x_hold)))
            else:
                self._x_hold = None
            v.send_velocity_ned(vx, vy, vz)
        self.log.append(LogRow(t, self.state, phase, pos[0], pos[2],
                               est.clearance_m if est.valid else math.nan, est.valid, target, vx, vz, pos[1], vy,
                               self.ctrl.bias_up))
