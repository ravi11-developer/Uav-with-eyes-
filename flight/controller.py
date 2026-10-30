"""A4: terrain-clearance controller.

Output is a velocity command in NED: vx forward (+north), vz (+down).
- Feedback: PID on clearance error (+ means too low -> climb).
- Look-ahead: the vision step flag lets the drone climb before an up-step reaches
  the footprint (climb_while_moving, 20 cm mode) or stop, climb, then go
  (stop_climb_go, 10/15 cm modes). Down-steps use feedback only (always safe).
- Floor failsafe: below failsafe_floor -> stop forward and climb at max rate.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from clearance_sources.base import ClearanceEstimate


@dataclass
class Command:
    vx: float           # m/s forward (NED north)
    vz: float           # m/s, NED down (+ = descend)
    phase: str          # FOLLOW | PRECLIMB | STOP_CLIMB | GO_OVER | FLOOR | HOLD
    target_m: float     # clearance target in use


class ClearanceController:
    def __init__(self, cfg: dict, margin_m: float = 0.04, step_min_m: float = 0.02,
                 climb_tol_m: float = 0.01):
        self.cfg = cfg
        g = cfg["gains"]
        self.kp, self.ki, self.kd, self.kff = g["kp"], g["ki"], g["kd"], g.get("kff", 0.0)
        self.sp = cfg["setpoint_m"]
        self.floor = cfg["failsafe_floor_m"]
        self.v = cfg["forward_speed_mps"]
        self.max_up = cfg["max_climb_rate_mps"]
        self.max_down = cfg["max_descent_rate_mps"]
        self.strategy = cfg["step_strategy"]
        self.half = cfg["drone"]["footprint_half_length_m"]
        self.margin = margin_m          # be at the new height this far before the edge
        self.step_min = step_min_m
        self.climb_tol = climb_tol_m
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.phase = "FOLLOW"
        self.hold_target = self.sp
        self.hold_step = 0.0

    def _pid(self, target: float, est: ClearanceEstimate, dt: float) -> float:
        """Return upward velocity (m/s) from the clearance error."""
        err = target - est.clearance_m
        self.integral = max(-0.05, min(0.05, self.integral + err * dt))
        return self.kp * err + self.ki * self.integral - self.kd * est.rate_mps

    def _clamp_up(self, up: float) -> float:
        return max(-self.max_down, min(self.max_up, up))

    def update(self, est: ClearanceEstimate, dt: float, forward: bool = True) -> Command:
        if not est.valid or math.isnan(est.clearance_m):
            return Command(0.0, 0.0, "HOLD", self.sp)          # mission handles the timeout
        v = self.v if forward else 0.0
        if est.clearance_m < self.floor:
            self.phase = "FLOOR"
            self.integral = 0.0
            return Command(0.0, -self.max_up, "FLOOR", self.sp)
        if self.phase == "FLOOR":
            self.phase = "FOLLOW"

        up_step = est.step_ahead_m > self.step_min and math.isfinite(est.step_distance_m)
        # Gap between the front of the footprint and the step edge.
        gap = est.step_distance_m - self.half if up_step else math.inf

        if self.strategy == "stop_climb_go":
            return self._stop_climb_go(est, dt, v, up_step, gap)
        return self._climb_while_moving(est, dt, v, up_step, gap)

    def _climb_while_moving(self, est, dt, v, up_step, gap) -> Command:
        if not up_step:
            up = self._pid(self.sp, est, dt)
            return Command(v, -self._clamp_up(up), "FOLLOW", self.sp)
        # Up-step in view: aim for setpoint + step and slow down just enough to get
        # there `margin` before the edge reaches the footprint.
        target = self.sp + est.step_ahead_m
        short = max(target - est.clearance_m - self.climb_tol, 0.0)
        room = max(gap - self.margin, 0.0)
        if short > 0:
            v = min(v, room * self.max_up / short)
            needed = short * v / room if room > 0 else self.max_up
        else:
            needed = 0.0
        up = self._pid(target, est, dt) + self.kff * needed
        return Command(v, -self._clamp_up(up), "PRECLIMB", target)

    def _stop_climb_go(self, est, dt, v, up_step, gap) -> Command:
        stop_gap = self.margin + 0.02
        if self.phase == "FOLLOW" and up_step and gap <= stop_gap + v * 0.5:
            self.phase = "STOP_CLIMB"
            self.hold_step = est.step_ahead_m
            self.hold_target = self.sp + est.step_ahead_m
        if self.phase == "STOP_CLIMB":
            if up_step and est.step_ahead_m > self.hold_step + self.step_min:   # taller than first seen
                self.hold_step = est.step_ahead_m
                self.hold_target = self.sp + est.step_ahead_m
            up = self._pid(self.hold_target, est, dt)
            if est.clearance_m >= self.hold_target - self.climb_tol:
                self.phase = "GO_OVER"
            return Command(0.0, -self._clamp_up(up), "STOP_CLIMB", self.hold_target)
        if self.phase == "GO_OVER":
            # Hold the raised height (relative to the lower floor) until the box is under us.
            if est.clearance_m < self.hold_target - self.hold_step / 2:
                self.phase = "FOLLOW"
                self.integral = 0.0
            else:
                up = self._pid(self.hold_target, est, dt)
                return Command(v, -self._clamp_up(up), "GO_OVER", self.hold_target)
        up = self._pid(self.sp, est, dt)
        return Command(v, -self._clamp_up(up), "FOLLOW", self.sp)
