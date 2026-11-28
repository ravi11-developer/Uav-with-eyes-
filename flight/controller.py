"""A4: terrain-clearance controller.

Output is a velocity command in NED: vx forward (+north), vz (+down).
- Feedback: PID on clearance error (+ means too low -> climb). The I term is sized to
  cancel the autopilot's vertical-velocity bias (baro EKF drift), see __init__.
- Look-ahead: the vision step flag lets the drone climb before an up-step reaches
  the footprint (climb_while_moving, 20 cm mode) or stop, climb, then go
  (stop_climb_go, 10/15 cm modes). Down-steps use feedback only (always safe).
- Slope feed-forward: v * tan(slope) so a ramp is followed without lag.
- Floor failsafe: below failsafe_floor -> stop forward and climb at max rate.
- Disturbance observer: ArduCopter tracks our vz setpoint against its baro EKF, which drifts, so the drone
  climbs/sinks faster than commanded (several cm/s; harsher simulated cases ~10 cm/s). The observer compares
  the vision height rate with a first-order model of the autopilot's response to our command and cancels the
  difference directly, instead of waiting for the I term to integrate a clearance error.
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
                 climb_tol_m: float = 0.01, max_bias_mps: float = 0.12, no_descent_gap_m: float = 0.30,
                 ap_tau_s: float = 0.35, observer_tau_s: float = 1.0):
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
        self.no_descent_gap_m = no_descent_gap_m
        self.i_band = 0.05
        # The integral term cancels the autopilot's vertical-velocity bias: it tracks our velocity
        # setpoint against its baro-based EKF, which drifts (several cm/s).
        self.i_max = max_bias_mps / self.ki if self.ki > 0 else 0.0
        self.no_step_ticks = 0
        self._last_integral = 0.0
        self.observer = cfg.get("bias_observer", True)
        self.ap_tau, self.obs_tau, self.max_bias = ap_tau_s, observer_tau_s, max_bias_mps
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.phase = "FOLLOW"
        self.hold_target = self.sp
        self.hold_step = 0.0
        self.no_step_ticks = 0
        self.bias_up = 0.0           # estimated extra climb rate the autopilot adds to our command (m/s, + = up)
        self._v_model = None         # modelled autopilot vertical response to our commands (m/s up)
        self._u_prev = 0.0           # last commanded climb rate (m/s up)

    def _pid(self, target: float, est: ClearanceEstimate, dt: float) -> float:
        """Return upward velocity (m/s) from the clearance error."""
        err = target - est.clearance_m
        out = self.kp * err + self.ki * self.integral - self.kd * est.rate_mps - self.bias_up
        # Anti-windup by saturation: don't integrate while the output is already at its limit in
        # the direction of the error (e.g. the long max-rate descent after a drop). An error-size
        # band alone froze the I term at a stale value and parked the drone 4.5 cm low; a 3 cm band was
        # too narrow, 5 cm (with the saturation check) was the best compromise over 2 courses x 8 seeds.
        saturated = (out >= self.max_up and err > 0) or (out <= -self.max_down and err < 0)
        self._last_integral = self.integral
        if not saturated and abs(err) < self.i_band:
            self.integral = max(-self.i_max, min(self.i_max, self.integral + err * dt))
            out = self.kp * err + self.ki * self.integral - self.kd * est.rate_mps - self.bias_up
        return out

    def observe(self, est: ClearanceEstimate, dt: float, up_cmd: float):
        """Learn the bias while someone else commands (the mission's take-off climb): up_cmd in m/s up."""
        if est.valid and math.isfinite(est.clearance_m):
            self._observe(est, dt)
            self._u_prev = up_cmd

    def _observe(self, est: ClearanceEstimate, dt: float):
        """Update bias_up from the height rate vs the modelled response to the last command."""
        if not self.observer or not math.isfinite(est.rate_mps):
            return
        if self._v_model is None:
            self._v_model = est.rate_mps
            return
        self._v_model += (self._u_prev - self._v_model) * min(1.0, dt / self.ap_tau)
        d = est.rate_mps - self._v_model
        self.bias_up += (d - self.bias_up) * min(1.0, dt / self.obs_tau)
        self.bias_up = max(-self.max_bias, min(self.max_bias, self.bias_up))

    def _clamp_up(self, up: float) -> float:
        return max(-self.max_down, min(self.max_up, up))

    def update(self, est: ClearanceEstimate, dt: float, forward: bool = True) -> Command:
        if not est.valid or math.isnan(est.clearance_m):
            self._v_model = None                                 # no rate: restart the model when vision returns
            return Command(0.0, 0.0, "HOLD", self.sp)          # mission handles the timeout
        self._observe(est, dt)
        cmd = self._update(est, dt, forward)
        if (cmd.phase != "FLOOR" and est.step_ahead_m > self.step_min and math.isfinite(est.step_distance_m)
                and est.step_distance_m - self.half < self.no_descent_gap_m and cmd.vz > 0
                and est.clearance_m < self.sp + est.step_ahead_m + self.climb_tol):
            # An up-step is close and we are not above the height it needs: don't descend into a gap we
            # are about to climb out of (descending at full rate then reversing overshoots below the floor).
            # Only below that height: blocking all descent made the drone ratchet up to 1 m in SITL
            # on the continuous landscape, where a higher surface is almost always in view.
            cmd.vz = 0.0
            # Anti-windup for this override: the PID asked to descend and was not allowed to, so its I term
            # must not keep integrating the (too high) error. It did, and on a gentle ramp the wound-up I
            # (-0.11 m/s) then drove the drone down while the ground rose under it (min 4.7 cm in 10 cm mode).
            self.integral = self._last_integral
        drop_close = est.step_ahead_m < 0 and est.step_distance_m - self.half < self.no_descent_gap_m
        if (cmd.vx > 0 and cmd.phase != "FLOOR" and math.isfinite(est.slope_rad) and est.slope_rad > 0
                and not drop_close):
            # Slope feed-forward, uphill only: on a ramp the surface rises v*tan(slope) under the moving
            # drone. Never downhill: the slope is fitted to the nearest *visible* surface (~0.12 m ahead),
            # which at a down-step edge is steep while the footprint is still over the box top. Only a *close*
            # drop disables it: any drop in view did, and switched it off on long ramps with a drop far ahead.
            up = -cmd.vz + cmd.vx * math.tan(min(0.6, est.slope_rad))
            cmd.vz = -self._clamp_up(up)
        self._u_prev = -cmd.vz
        return cmd

    def _update(self, est: ClearanceEstimate, dt: float, forward: bool) -> Command:
        v = self.v if forward else 0.0
        if est.clearance_m < self.floor:
            self.phase = "FLOOR"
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
        """Stop before an up-step, climb to setpoint + step, then fly over it.

        The step height is always relative to the surface currently under the footprint,
        so the hold target is refreshed from every new estimate (a stale value is wrong as
        soon as the surface under the drone changes, e.g. leaving the previous box)."""
        stop_gap = self.margin + 0.02
        if self.phase == "FOLLOW" and up_step and gap <= stop_gap + v * 0.5:
            self.phase = "STOP_CLIMB"
            self.no_step_ticks = 0
        if self.phase in ("STOP_CLIMB", "GO_OVER"):
            if up_step:
                self.no_step_ticks = 0
                self.hold_step = est.step_ahead_m
                self.hold_target = self.sp + est.step_ahead_m
            else:
                self.no_step_ticks += 1
            if self.no_step_ticks >= 3:            # step is now under the footprint (or gone)
                self.phase = "FOLLOW"
            else:
                up = self._pid(self.hold_target, est, dt)
                if self.phase == "STOP_CLIMB" and est.clearance_m >= self.hold_target - self.climb_tol:
                    self.phase = "GO_OVER"
                vx = v if self.phase == "GO_OVER" else 0.0
                return Command(vx, -self._clamp_up(up), self.phase, self.hold_target)
        up = self._pid(self.sp, est, dt)
        return Command(v, -self._clamp_up(up), "FOLLOW", self.sp)
