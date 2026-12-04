#!/usr/bin/env python3
"""Fly over the marker line: hover over the start, or fly straight along the line. Runs on the Pi.

    OV9281 camera -> ArUco markers -> drone pose -> Pixhawk (VISION_POSITION_ESTIMATE, every camera frame)
    this script -> GUIDED position + velocity setpoints: take off, hover / fly along the line, land

No mocap, no GPS, no optical flow, no compass, no TF-Luna: the markers give position, height and heading.

Course frame: x along the line (the printed arrows), y to the LEFT, z UP, cm on screen. Origin = the start mark
on the floor, under the drone's centre. z = height of the landing-gear bottom above the FLOOR; the
clearance = z - the surface below (terrain maps).

    python3 line/line_nav.py --check                      # bench / on the start mark: never arms
    python3 line/line_nav.py --hover 20                   # take off to 15 cm, hover 20 s, land
    python3 line/line_nav.py --line 200                   # take off, fly 200 cm along the line at 5 cm/s, land
    python3 line/line_nav.py --sim --hover 20             # the same in ArduCopter SITL (line/sim_line.sh)
    python3 line/line_nav.py --map line/markers_terrain.yaml --line end --back --height 15
                                                          # TERRAIN: 15 cm above every box top (see below)

Terrain following: if the map has a `terrain:` list (boxes: x range + height, line/terrain.py), --height is the
CLEARANCE of the landing gear above whatever is below the drone, kept constant over every surface. The climb
starts early enough that the frame (footprint + --edge-margin) is at the new height before it reaches a step,
and it comes down only after the whole frame has passed the edge. Without a terrain list the floor is flat (0).

Start-up: checks (camera rate, markers, EKF = markers, heading, IMU tilt = camera tilt, drone on the start mark),
the plan is printed, you type "go", then the PILOT flips SwC to GUIDED: that is the start signal.

It LANDS by itself when: no marker for 1.5 s (it holds still while markers are missing for less), the EKF and the
markers disagree by 25 cm for 0.5 s, it is 25 cm from its setpoint, it is more than 25 cm off the line, 20 cm above
its planned height or higher than --max-height, closer than a few cm to a surface below it (terrain), near the
end of the mapped markers, or Ctrl+C. If the pilot switches out of GUIDED, the script stops
commanding at once (the pilot has it) but keeps sending the marker position, which Loiter needs.
ArduPilot itself lands if this script dies (no heartbeat for 2 s, FS_GCS_ENABLE) or the setpoints stop.
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
os.environ.setdefault("MAVLINK20", "1")

from marker_feed import MarkerFeed, RealCamera, SimCamera  # noqa: E402
from marker_pose import MAP_PATH, load_map, roll_pitch_of, yaw_of  # noqa: E402
from terrain import HeightProfile, Terrain  # noqa: E402

F = np.diag([1.0, -1.0, -1.0])          # course z-up (x, y left, z up) <-> NED; FLU <-> FRD body
MODE_NAMES = {0: "STABILIZE", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL", 9: "LAND",
              16: "POSHOLD", 17: "BRAKE"}
MAX_SPEED_CM_S = 15.0

# Safety limits (m, s)
HOLD_AFTER_S = 0.3        # markers older than this: the path stops advancing (the drone holds its setpoint)
LAND_AFTER_S = 1.5        # no marker for this long: land
EKF_DIFF_M = 0.25         # EKF and markers disagree by more than this for EKF_DIFF_FOR_S: land
EKF_DIFF_FOR_S = 0.5      #   (was 0.15 m at once: one bad frame landed the 12-04 12:04 / 12:17 / 12:35 flights;
                          #   a short disagreement now gets the chance to close again)
OFF_TARGET_M = 0.25       # this far from the setpoint (sideways / along / BELOW it): land. Above it is the
                          #   too-high check's job (ABOVE_PLAN_M for HIGH_FOR_S): the 12-04 18:28 / 18:54 / 18:56
                          #   flights bobbed 37-57 cm around a 40 cm setpoint and one +21 cm frame landed them here
OFF_LINE_M = 0.25         # this far left/right of the line: land
END_MARGIN_M = 0.5        # the camera looks ahead: keep the drone this far before the last marker (--end-margin)
END_BUFFER_M = 0.05       # --line end stops this far before the limit: a small overshoot must not trigger a landing
ABOVE_PLAN_M = 0.25       # this far above the planned height (surface + clearance), or above --max-height,
HIGH_FOR_S = 0.5          #   for HIGH_FOR_S: land (was 0.20 m / 0.3 s until 12-04 evening: the height bounce of
                          #   +-10-17 cm, EKF agreeing, kept tripping it). Was one frame: 2-4-marker frames read 5-12 cm high and
                          #   landed the 12-04 17:21 / 17:51 / 18:02 flights (the EKF was +10 cm, not +20).
MIN_CLEAR_M = 0.04        # gear closer than this to the surface under the footprint for LOW_FOR_S during the path:
LOW_FOR_S = 0.3           #   land (vision height jitters +-3-4 cm frame to frame: needs to last 0.3 s)


def cm(v) -> str:
    return "x {:6.1f}  y {:6.1f}  z {:5.1f} cm".format(*(100 * np.asarray(v, float)))


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


# ---------------------------------------------------------------- path
@dataclass
class Leg:
    """Straight line p0 -> p1 in T seconds, minimum-jerk (smooth start and stop). p0 == p1: hold for T s."""
    name: str
    p0: np.ndarray
    p1: np.ndarray
    T: float
    zf: HeightProfile | None = None      # terrain: the height comes from the profile at the commanded x

    @property
    def hold(self) -> bool:
        return bool(np.allclose(self.p0, self.p1))

    def at(self, t: float) -> tuple[np.ndarray, np.ndarray]:
        if self.T <= 0 or self.hold:
            p, v = self.p1.copy(), np.zeros(3)
        else:
            u = min(max(t / self.T, 0.0), 1.0)
            s = 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5
            ds = (30 * u ** 2 - 60 * u ** 3 + 30 * u ** 4) / self.T
            p, v = self.p0 + (self.p1 - self.p0) * s, (self.p1 - self.p0) * ds
        if self.zf is not None:
            p[2] = self.zf(p[0])
            v[2] = self.zf.slope_at(p[0]) * v[0]
        return p, v


def move(name: str, p0, p1, v_max: float) -> Leg:
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    return Leg(name, p0, p1, max(1.875 * float(np.linalg.norm(p1 - p0)) / v_max, 1.0))


def hold(name: str, p, seconds: float) -> Leg:
    p = np.asarray(p, float)
    return Leg(name, p, p.copy(), seconds)


def plan_hover(start, seconds: float) -> list[Leg]:
    return [hold("hover", start, seconds)]


def plan_line(start, length: float, v_max: float, hold_s: float, back: bool = False) -> list[Leg]:
    """From where the take-off ended: onto the line's centre, hold, along the line, hold; with back=True also
    back along the line to the start and hold there. (Then it lands.)"""
    centre = np.array([start[0], 0.0, start[2]])
    end = centre + np.array([length, 0.0, 0.0])
    legs = []
    if abs(start[1]) > 0.01:
        legs.append(move("centre", start, centre, v_max))
    legs += [hold("hold start", centre, hold_s), move("line", centre, end, v_max), hold("hold end", end, hold_s)]
    if back:
        legs += [move("back", end, centre, v_max), hold("hold home", centre, hold_s)]
    return legs


# ---------------------------------------------------------------- Pixhawk
class Pixhawk:
    """ArduCopter over MAVLink through the repo's flight/bridge.py (heartbeat for ArduPilot's GCS failsafe,
    EKF origin, arming, GUIDED, take-off, land). Everything here is in the course frame (z up)."""

    def __init__(self, url: str, sim: bool):
        from flight.bridge import MODE_GUIDED, MODE_LAND, MavlinkBridge
        from pymavlink import mavutil
        self.mavutil = mavutil
        self.GUIDED, self.LAND = MODE_GUIDED, MODE_LAND
        self.b = MavlinkBridge(url, rate_hz=20.0, ground_truth=sim, truth_for_control=False,
                               heartbeat_timeout_s=30.0)
        L = mavutil.mavlink
        self.mask = (L.POSITION_TARGET_TYPEMASK_AX_IGNORE | L.POSITION_TARGET_TYPEMASK_AY_IGNORE
                     | L.POSITION_TARGET_TYPEMASK_AZ_IGNORE | L.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE)
        self.t0 = time.monotonic()
        # EKF height minus marker height (m), measured in preflight() and then frozen. ArduPilot's local height
        # can sit a constant amount off the vision height (EKF origin, IMU above the gear bottom).
        self.z_off = 0.0

    def send_vision(self, t: float, p, R):
        n = F @ np.asarray(p, float)
        Rn = F @ R @ F
        yaw = math.atan2(Rn[1, 0], Rn[0, 0])
        pitch = -math.asin(max(-1.0, min(1.0, Rn[2, 0])))
        roll = math.atan2(Rn[2, 1], Rn[2, 2])
        self.b.m.mav.vision_position_estimate_send(int(t * 1e6), n[0], n[1], n[2], roll, pitch, yaw)

    def ekf(self):
        """(age_s, position in the course frame) from LOCAL_POSITION_NED, or None."""
        with self.b._lock:
            pos, t = self.b._pos, self.b._pos_t
        return None if not t else (time.monotonic() - t, F @ np.asarray(pos, float) - np.array([0, 0, self.z_off]))

    def attitude(self) -> tuple[float, float, float]:
        return self.b.attitude_rpy()

    def send_target(self, q, v, yaw_ned: float):
        n = F @ (np.asarray(q, float) + np.array([0.0, 0.0, self.z_off]))
        vn = F @ np.asarray(v, float)
        self.b.m.mav.set_position_target_local_ned_send(
            int((time.monotonic() - self.t0) * 1000), self.b.m.target_system, self.b.m.target_component,
            self.mavutil.mavlink.MAV_FRAME_LOCAL_NED, self.mask,
            n[0], n[1], n[2], vn[0], vn[1], vn[2], 0, 0, 0, yaw_ned, 0)

    def mode(self) -> int:
        return self.b.mode()

    def mode_name(self) -> str:
        return MODE_NAMES.get(self.mode(), f"mode {self.mode()}")

    def armed(self) -> bool:
        return self.b.armed()

    def close(self):
        self.b.close()


# ---------------------------------------------------------------- pre-flight checks
def preflight(feed: MarkerFeed, px: Pixhawk, end_x: float | None, check_only: bool,
              timeout_s: float = 120.0, ground_fn=lambda x: 0.0) -> bool:
    """Wait until everything agrees for 2 s. check_only: keep printing (bench test) until Ctrl+C.
    ground_fn(x): height of the surface the drone stands on at x (terrain maps: the start platform)."""
    t0, ok_since = time.monotonic(), None
    last = (*feed.counts(), time.monotonic())
    dz_hist: list[float] = []
    while True:
        time.sleep(0.5)
        now = time.monotonic()
        frames, good = feed.counts()
        fps = (frames - last[0]) / (now - last[2])
        pps = (good - last[1]) / (now - last[2])
        last = (frames, good, now)
        cur, e = feed.current(), px.ekf()
        roll_i, pitch_i, yaw_e = px.attitude()
        problems, notes = [], []
        line = f"camera {fps:4.1f} fps, pose {pps:4.1f}/s, {feed.proc_ms:3.0f} ms"
        if feed.error:
            problems.append(f"camera/markers error: {feed.error}")
        if feed.unknown_ids:
            notes.append(f"ids not in the map: {sorted(feed.unknown_ids)}")
        if cur is None or cur[0] > 0.3:
            problems.append("no marker pose (are markers in view? seen ids: "
                            f"{feed.last_seen_ids or 'none'})")
        else:
            age, pose = cur
            yaw_m = pose.yaw
            roll_m, pitch_m = roll_pitch_of(pose.R)
            line += f" | {pose.n}/{pose.n_seen} markers | drone {cm(pose.p)} yaw {math.degrees(yaw_m):5.1f}"
            if pps < 12:
                problems.append(f"only {pps:.0f} poses/s (need >= 12)")
            if pose.n < 2:
                problems.append("fewer than 2 markers agree")
            ground = ground_fn(pose.p[0])
            if abs(pose.p[2] - ground) > 0.03:
                where = "on the floor" if ground == 0 else f"on its {100 * ground:.0f} cm start surface"
                problems.append(f"drone {where} should read z ~{100 * ground:.0f}, reads {100 * pose.p[2]:.1f} cm "
                                "(camera height/tilt in config/drone.yaml, marker size, calibration, or the "
                                "terrain: heights in the map wrong?)")
            if abs(pose.p[1]) > 0.08:
                problems.append(f"drone {100 * pose.p[1]:.0f} cm {'left' if pose.p[1] > 0 else 'right'} of the line")
            # The CAMERA must look along the line: drone heading = the camera's mount yaw (180: tail first).
            cam_yaw = math.radians(feed.cam_cfg.get("mount_yaw_deg", 0.0))
            if abs(math.degrees(wrap(yaw_m - cam_yaw))) > 10:
                problems.append(f"camera not looking along the line (drone yaw {math.degrees(yaw_m):.0f} deg, "
                                f"should be {math.degrees(cam_yaw):.0f})")
            if end_x is not None and pose.p[0] > end_x - 0.2:
                problems.append("drone too close to the end of the markers for this flight")
            if e is None or e[0] > 0.5:
                problems.append("no position from the EKF yet")
                line += " | EKF: none yet"
            else:
                dz_hist = (dz_hist + [float(e[1][2] + px.z_off - pose.p[2])])[-4:]
                px.z_off = float(np.median(dz_hist))
                spread = max(dz_hist) - min(dz_hist)
                e_corr = e[1] + np.array([0.0, 0.0, dz_hist[-1] - px.z_off])
                diff = float(np.linalg.norm(e_corr - pose.p))
                dyaw = math.degrees(wrap(yaw_e + yaw_m))              # NED yaw = -FLU yaw
                line += f" | EKF off {100 * diff:4.1f} cm (z offset {100 * px.z_off:4.1f}), yaw {dyaw:5.1f}"
                if len(dz_hist) < 4 or spread > 0.03:
                    problems.append(f"EKF height offset not steady yet ({100 * spread:.0f} cm)")
                if abs(px.z_off) > 0.5:
                    problems.append(f"EKF height offset {100 * px.z_off:.0f} cm too big: reboot the Pixhawk")
                if diff > 0.03:
                    problems.append(f"EKF position {100 * diff:.0f} cm from the markers")
                if abs(dyaw) > 5:
                    problems.append(f"EKF heading {dyaw:.0f} deg from the markers")
            dr, dp = math.degrees(wrap(roll_i - roll_m)), math.degrees(wrap(pitch_i - pitch_m))
            line += f" | IMU-camera tilt roll {dr:4.1f} pitch {dp:4.1f}"
            if abs(dr) > 4 or abs(dp) > 4:
                problems.append("IMU tilt differs from the camera's (mount tilt in config/drone.yaml wrong?)")
        print(f"{line} | {px.mode_name()}{' ARMED' if px.armed() else ''} | "
              f"{'OK' if not problems else 'WAIT: ' + '; '.join(problems)}"
              + (f" | note: {'; '.join(notes)}" if notes else ""), flush=True)
        if check_only:
            continue
        ok_since = (ok_since or now) if not problems else None
        if ok_since and now - ok_since >= 2.0:
            return True
        if now - t0 > timeout_s:
            print("Pre-flight checks did not pass: not flying.")
            return False


# ---------------------------------------------------------------- flight
class Flight:
    def __init__(self, feed: MarkerFeed, px: Pixhawk, end_x: float, max_height: float, log_path: Path | None,
                 profile: HeightProfile, terrain: Terrain, foot: float):
        """profile: planned height along x (surface + clearance); terrain + foot (footprint half length, m):
        what is under the drone, for the too-low check."""
        self.feed, self.px = feed, px
        self.end_x, self.max_height = end_x, max_height
        self.profile, self.terrain, self.foot = profile, terrain, foot
        self.min_clear = min(MIN_CLEAR_M, 0.4 * profile.clearance)
        self.low_since: float | None = None
        self.high_since: float | None = None             # too high (above plan / max height) since then
        self.diff_since: float | None = None             # EKF and markers apart by > EKF_DIFF_M since then
        self.rows: list = []
        self.log_path = log_path
        self.t0 = time.monotonic()
        self.events: list[str] = []

    def say(self, msg: str):
        print(msg, flush=True)
        self.events.append(f"{time.monotonic() - self.t0:.1f} s: {msg}")

    def log(self, phase: str, cur, e, target):
        def c3(v):
            return ["", "", ""] if v is None else [f"{100 * x:.2f}" for x in v]
        age = "" if cur is None else f"{1000 * cur[0]:.0f}"
        n = "" if cur is None else cur[1].n
        p = None if cur is None else cur[1].p
        yaw = "" if cur is None else f"{math.degrees(cur[1].yaw):.2f}"
        ground = "" if p is None else f"{100 * self.terrain.under(p[0], 0.03):.2f}"
        roll, pitch, _ = self.px.attitude()
        motors, vibe, batt = self.px.b.telemetry()
        self.rows.append([f"{time.monotonic() - self.t0:.3f}", phase, self.px.mode_name(), int(self.px.armed()),
                          n, age, *c3(p), yaw, *c3(e), *c3(target), ground,
                          f"{math.degrees(roll):.2f}", f"{math.degrees(pitch):.2f}",
                          *(motors or [""] * 4), *(["", "", "", ""] if vibe is None else
                                                   [f"{v:.1f}" for v in vibe[:3]] + [vibe[3]]),
                          "" if batt is None else f"{batt:.2f}"])

    def save(self):
        if not self.log_path or not self.rows:
            return
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        with open(self.log_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "phase", "mode", "armed", "markers", "pose_age_ms", "x_cm", "y_cm", "z_cm",
                        "yaw_deg", "ekf_x_cm", "ekf_y_cm", "ekf_z_cm", "target_x_cm", "target_y_cm", "target_z_cm",
                        "ground_cm", "imu_roll_deg", "imu_pitch_deg", "m1_pwm", "m2_pwm", "m3_pwm", "m4_pwm",
                        "vibe_x", "vibe_y", "vibe_z", "clip", "batt_v"])
            w.writerows(self.rows)
        jumps = getattr(self.feed, "jumps_rejected", 0)
        with open(self.log_path.with_suffix(".events.txt"), "w") as f:
            f.write("\n".join(self.events + [f"lone-marker poses dropped as jumps: {jumps}"]) + "\n")
        print(f"Log: {self.log_path}")

    def danger(self, target) -> str | None:
        cur, e = self.feed.current(), self.px.ekf()
        if cur is None or cur[0] > LAND_AFTER_S:
            return f"no marker for more than {LAND_AFTER_S} s"
        if cur[0] > HOLD_AFTER_S:
            return None                                       # holding still, positions are stale: no checks
        p = cur[1].p
        if e is not None and np.linalg.norm(e[1] - p) > EKF_DIFF_M:
            self.diff_since = self.diff_since or time.monotonic()
            if time.monotonic() - self.diff_since >= EKF_DIFF_FOR_S:
                return f"EKF and markers disagree by more than {100 * EKF_DIFF_M:.0f} cm for {EKF_DIFF_FOR_S} s"
        else:
            self.diff_since = None
        if abs(p[1]) > OFF_LINE_M:
            return f"more than {100 * OFF_LINE_M:.0f} cm off the line"
        too_high = None
        if p[2] > self.max_height:
            too_high = f"higher than {100 * self.max_height:.0f} cm"
        elif p[2] - self.profile(p[0]) > ABOVE_PLAN_M:
            too_high = f"more than {100 * ABOVE_PLAN_M:.0f} cm above the planned height"
        if too_high:
            self.high_since = self.high_since or time.monotonic()
            if time.monotonic() - self.high_since >= HIGH_FOR_S:
                return f"{too_high} for {HIGH_FOR_S} s"
        else:
            self.high_since = None
        if target is not None:                        # on the path (not take-off / landing): too close below?
            if p[2] - self.terrain.under(p[0], self.foot) < self.min_clear:
                self.low_since = self.low_since or time.monotonic()
                if time.monotonic() - self.low_since >= LOW_FOR_S:
                    return (f"landing gear within {100 * self.min_clear:.0f} cm of the surface below "
                            f"for {LOW_FOR_S} s")
            else:
                self.low_since = None
        if p[0] > self.end_x:
            return "near the end of the markers"
        if target is not None and np.linalg.norm(np.minimum(p - target, [np.inf, np.inf, 0.0])) > OFF_TARGET_M:
            return f"more than {100 * OFF_TARGET_M:.0f} cm from the setpoint"
        return None

    def land(self, why: str):
        self.say(f"!! LANDING: {why}")
        self.px.b.land()

    def status(self, phase, cur, target):
        if cur is None:
            print(f"[{phase}] {self.px.mode_name()} | no marker pose", flush=True)
            return
        age, pose = cur
        err = "" if target is None else f" | off setpoint {100 * np.linalg.norm(pose.p - target):4.1f} cm"
        clr = "" if self.terrain.flat else \
            f" | clearance {100 * (pose.p[2] - self.terrain.under(pose.p[0], 0.03)):4.1f} cm"
        print(f"[{phase}] {self.px.mode_name()} | {pose.n} markers, {1000 * age:3.0f} ms | {cm(pose.p)} "
              f"yaw {math.degrees(pose.yaw):5.1f}{clr}{err}", flush=True)

    def wait_until_disarmed(self, phase: str, timeout_s: float = 60.0):
        t_end = time.monotonic() + timeout_s
        last_print = 0.0
        while self.px.armed() and time.monotonic() < t_end:
            cur, e = self.feed.current(), self.px.ekf()
            self.log(phase, cur, None if e is None else e[1], None)
            if phase == "land" and self.px.mode() not in (self.px.LAND, self.px.GUIDED):
                phase = "pilot"
                self.say(f"Pilot switched to {self.px.mode_name()}: the pilot has the drone.")
            if time.monotonic() - last_print > 1.0:
                last_print = time.monotonic()
                self.status(phase, cur, None)
            time.sleep(0.05)
        self.say("Disarmed." if not self.px.armed() else "Still armed after the timeout: the pilot must land/disarm.")

    def fly(self, make_legs, wait_for_pilot: bool) -> bool:
        """Arm, take off to the planned height over the start (surface + clearance), fly make_legs(start) ->
        [Leg] with the height from the profile, land."""
        px = self.px
        if wait_for_pilot:
            print("\n>>> PILOT: flip SwC to GUIDED to start (Ctrl+C here to cancel) <<<", flush=True)
            while px.mode() != px.GUIDED:
                cur = self.feed.current()
                if cur is None or cur[0] > LAND_AFTER_S:
                    print("Not starting: markers lost.")
                    return False
                time.sleep(0.1)
            self.say("GUIDED: starting.")
        else:
            px.b.start_guided()
        try:
            px.b.arm()
        except RuntimeError as err:
            self.say(f"Arming refused: {err}")
            return False
        yaw_hold = px.attitude()[2]
        x0, z0 = self.feed.current()[1].p[0], self.feed.current()[1].p[2]
        height = self.profile(x0)
        climb = height - z0
        self.say(f"Armed. Taking off to {100 * height:.0f} cm (climb {100 * climb:.0f} cm, "
                 f"{100 * self.profile.clearance:.0f} cm above the surface) ...")
        px.b.takeoff(climb)
        phase, legs, k, t_leg, target = "takeoff", None, 0, 0.0, None
        zh: list[tuple[float, float]] = []
        t_phase = last_tick = last_print = time.monotonic()
        completed = False
        try:
            while True:
                now = time.monotonic()
                dt, last_tick = now - last_tick, now
                cur, e = self.feed.current(), px.ekf()
                q = None if cur is None else cur[1].p
                stale = cur is None or cur[0] > HOLD_AFTER_S
                if not px.armed():
                    self.say("Disarmed in flight (kill switch?).")
                    break
                if px.mode() != px.GUIDED:
                    self.say(f"Pilot switched to {px.mode_name()}: stopped commanding, the pilot has the drone.")
                    self.wait_until_disarmed("pilot")
                    return False
                why = self.danger(target)
                if why:
                    self.land(why)
                    break
                if phase == "takeoff" and not stale:
                    # Let ArduPilot's take-off finish and settle (taking over mid-climb overshoots, SITL)
                    zh.append((now, q[2]))
                    zh[:] = [(t, z) for t, z in zh if now - t <= 1.0]
                    # Settled = the 1 s AVERAGE is within 3 cm of the height and no frame is 7 cm off.
                    # (2026-12-04: requiring EVERY frame within 3 cm never passed on the real drone: the
                    # camera height jitters +-3-4 cm frame to frame in prop wash -> "did not settle" in 25 s.)
                    zs = [z for _, z in zh]
                    settled = (len(zh) >= 10 and now - zh[0][0] >= 0.9
                               and abs(float(np.mean(zs)) - height) < 0.03
                               and max(abs(z - height) for z in zs) < 0.07)
                    if settled:
                        start = q.copy()
                        start[2] = height
                        legs = make_legs(start)
                        for L in legs:
                            L.zf = self.profile          # height = surface + clearance along the path
                        phase, k, t_leg = "legs", 0, 0.0
                        self.say(f"At {100 * q[2]:.0f} cm. Path: " + " | ".join(f"{L.name} {L.T:.0f} s" for L in legs))
                    elif now - t_phase > 25:
                        self.land("take-off did not settle at the height in 25 s")
                        break
                if phase == "legs":
                    if not stale:                    # markers missing: the path pauses, the drone holds
                        t_leg += dt
                    leg = legs[k]
                    if t_leg >= leg.T:
                        if leg.hold and q is not None:
                            self.say(f"   {leg.name}: done, {100 * np.linalg.norm(q - leg.at(leg.T)[0]):.1f} cm from the point")
                        k, t_leg = k + 1, 0.0
                        if k == len(legs):
                            completed = True
                            self.say("Path done. Landing.")
                            px.b.land()
                            break
                        leg = legs[k]
                        self.say(f"-> {leg.name}" + ("" if leg.hold else
                                 f" ({100 * np.linalg.norm(leg.p1 - leg.p0):.0f} cm, {leg.T:.0f} s)"))
                    target, vel = leg.at(t_leg)
                    px.send_target(target, vel if not stale else np.zeros(3), yaw_hold)
                if now - last_print > 0.5:
                    last_print = now
                    self.status(phase if phase != "legs" else legs[k].name, cur, target)
                self.log(phase if phase != "legs" else legs[k].name, cur, None if e is None else e[1], target)
                time.sleep(0.05)
        except KeyboardInterrupt:
            self.land("Ctrl+C")
        self.wait_until_disarmed("land")
        return completed

    def summary(self):
        by: dict[str, list[float]] = {}
        for r in self.rows:
            if r[6] and r[13]:
                d = math.dist([float(x) for x in r[6:9]], [float(x) for x in r[13:16]])
                by.setdefault(r[1], []).append(d)
        if by:
            print("\nDistance from the setpoint (cm), by the markers:  leg: mean / max")
            for name, d in by.items():
                print(f"   {name:10s}: {np.mean(d):5.1f} / {np.max(d):5.1f}")


# ---------------------------------------------------------------- command line
def main(argv=None):
    ap = argparse.ArgumentParser(description="Hover over / fly along the ArUco marker line (no mocap).")
    ap.add_argument("--sim", action="store_true", help="ArduCopter SITL: simulated camera from the simulator's truth")
    ap.add_argument("--pixhawk", help="MAVLink connection (default /dev/ttyACM0,115200; --sim: tcp:127.0.0.1:5760)")
    ap.add_argument("--map", default=str(MAP_PATH), help="marker map (default line/markers_line.yaml)")
    ap.add_argument("--check", action="store_true", help="bench test: camera, markers, EKF; never arms")
    ap.add_argument("--hover", type=float, metavar="SECONDS", help="take off, hover over the start, land")
    ap.add_argument("--line", metavar="CM|end", help="take off, fly this far along the line (or 'end': as far "
                    "as the markers allow, see --end-margin), land")
    ap.add_argument("--back", action="store_true", help="with --line: fly back to the start before landing")
    ap.add_argument("--end-margin", type=float, default=100 * END_MARGIN_M, metavar="CM",
                    help=f"stay this far before the last marker (camera looks ahead; default "
                         f"{100 * END_MARGIN_M:.0f}, min 20)")
    ap.add_argument("--height", "--clearance", dest="height", type=float, default=15.0,
                    help="clearance of the landing gear above the surface below, cm (terrain maps: kept constant "
                         "over every box; flat maps: above the floor)")
    ap.add_argument("--edge-margin", type=float, default=5.0, metavar="CM",
                    help="terrain: extra distance beyond the landing-gear footprint at which a higher surface "
                         "already counts (position error; default 5)")
    ap.add_argument("--climb-rate", type=float, default=5.0, metavar="CM_S",
                    help="terrain: fastest climb/descent at a step, cm/s (default 5, max 15)")
    ap.add_argument("--speed", type=float, default=5.0, help=f"top speed along the line, cm/s (max {MAX_SPEED_CM_S:.0f})")
    ap.add_argument("--hold", type=float, default=3.0, help="seconds to hold at the start and end of the line")
    ap.add_argument("--max-height", type=float, metavar="CM",
                    help="land if higher than this above the FLOOR, cm (default: highest planned height + 20)")
    ap.add_argument("--no-calib", action="store_true", help="nominal lens instead of config/mono_calib.yaml "
                                                            "(first look only: distances can be far off)")
    ap.add_argument("--fps", type=float, default=30.0, help="camera frames per second")
    ap.add_argument("--yes", action="store_true", help="don't ask for 'go' (SITL)")
    ap.add_argument("--log", default=str(HERE / "logs"), help="folder for the flight log ('' = none)")
    ap.add_argument("--sim-blind", metavar="T0,T1", help="SITL: no markers from T0 to T1 s after take-off starts")
    ap.add_argument("--stream", type=int, default=8000, metavar="PORT",
                    help="live camera picture on http://<pi>:PORT/ for the laptop's browser (0 = off; real camera only)")
    a = ap.parse_args(argv)

    if sum(x is not None and x is not False for x in (a.hover, a.line, a.check or None)) != 1:
        ap.error("give exactly one of --check, --hover SECONDS, --line CM")
    if not 5 <= a.height <= 40:
        ap.error("--height must be 5..40 cm")
    if not 1 <= a.speed <= MAX_SPEED_CM_S:
        ap.error(f"--speed must be 1..{MAX_SPEED_CM_S:.0f} cm/s")
    if a.line is not None and a.line != "end":
        try:
            float(a.line)
        except ValueError:
            ap.error("--line takes a distance in cm or 'end'")
    if a.back and a.line is None:
        ap.error("--back goes with --line")
    if a.end_margin < 20:
        ap.error("--end-margin must be at least 20 cm (the camera must still see 2+ markers ahead)")
    if not 0 <= a.edge_margin <= 20:
        ap.error("--edge-margin must be 0..20 cm")
    if not 1 <= a.climb_rate <= MAX_SPEED_CM_S:
        ap.error(f"--climb-rate must be 1..{MAX_SPEED_CM_S:.0f} cm/s")

    from clearance_sources.base import load_config
    cfg = load_config()
    mmap = load_map(a.map)
    end_x = max(m.x for m in mmap.values()) - a.end_margin / 100.0
    terrain = Terrain.load(a.map)
    foot = float(cfg["drone"].get("footprint_half_length_m", 0.12))
    profile = terrain.profile(a.height / 100.0, foot + a.edge_margin / 100.0, a.climb_rate / a.speed)
    url = a.pixhawk or ("tcp:127.0.0.1:5760" if a.sim else "/dev/ttyACM0,115200")

    print(f"Marker map: {len(mmap)} markers, x {100 * min(m.x for m in mmap.values()):.0f} .. "
          f"{100 * max(m.x for m in mmap.values()):.0f} cm; flights must stay before x {100 * end_x:.0f} cm")
    print(f"Pixhawk: {url}")
    px = Pixhawk(url, a.sim)
    if a.sim:
        # SITL only: the boot-time gyro calibration often ends "Gyros inconsistent" and arming is refused.
        # Recalibrate the gyros now (the simulated drone sits still); never done on the real drone.
        from pymavlink import mavutil
        px.b._command(mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION, 1, 0, 0, 0, 0, 0, 0)
        time.sleep(6.0)

    K = dist = None
    if a.sim:
        # SITL's ground is flat: put the simulated drone's start on the start surface of the terrain (platform)
        g0 = terrain.under(0.0, foot)
        # SITL's truth frame starts along the drone's NOSE; the course's +x is where the CAMERA looks (mount yaw m,
        # 180 = tail camera): rotate the truth into the course frame, or the simulated camera looks away from it.
        m = math.radians(cfg["drone"]["mono_camera"].get("mount_yaw_deg", 0.0))
        cm_, sm_ = math.cos(m), math.sin(m)

        def sim_pose():
            x, y, z, roll, pitch, yaw = px.b.true_pose()     # NED: x nose at start, y right, z down, yaw CW
            return (cm_ * x - sm_ * y, sm_ * x + cm_ * y, z - g0, roll, pitch, yaw + m)
        camera = SimCamera(cfg, mmap, sim_pose)
    else:
        camera = RealCamera(cfg, fps=a.fps)
        if not a.no_calib:
            from perception.calibration import load_mono_calib
            K, dist = load_mono_calib(cfg)
        else:
            print("!! --no-calib: nominal lens model, distances can be far off. Bench look only, don't fly.")
    feed = MarkerFeed(cfg, mmap, px.send_vision, px.attitude, camera=camera, K=K, dist=dist, fps=a.fps).start()
    if a.stream and not a.sim:
        try:
            from marker_feed import LivePreview
            LivePreview(feed, a.stream)
            print(f"Live camera: http://raspberrypi.local:{a.stream}/  (green = markers used, red = seen, not used)")
        except OSError as err:                           # port busy (bench_aruco still running?): fly without it
            print(f"!! live camera not started ({err}); is tools.bench_aruco still running? Flying without it.")

    if a.check:
        print("Bench check: never arms. Ctrl+C to stop.")
        try:
            preflight(feed, px, None, check_only=True, ground_fn=lambda x: terrain.under(x, foot))
        except KeyboardInterrupt:
            pass
        feed.stop()
        px.close()
        return 0

    v = a.speed / 100.0
    if a.line == "end":
        goal_x = end_x - END_BUFFER_M                               # absolute x of the far end
        make_legs = lambda s: plan_line(s, max(goal_x - s[0], 0.0), v, a.hold, a.back)   # noqa: E731
        what = f"fly along the line to x {100 * goal_x:.0f} cm at {a.speed:.0f} cm/s"
        need_x = 0.10                                               # at least 10 cm to fly
    elif a.line is not None:
        length = float(a.line) / 100.0
        if length <= 0:
            ap.error("--line must be > 0")
        make_legs = lambda s: plan_line(s, length, v, a.hold, a.back)   # noqa: E731
        what = f"fly {float(a.line):.0f} cm along the line at {a.speed:.0f} cm/s"
        need_x = length
    else:
        make_legs = lambda s: plan_hover(s, a.hover)                # noqa: E731
        what = f"hover {a.hover:.0f} s"
        need_x = 0.0

    if not preflight(feed, px, end_x - need_x + 0.2, check_only=False,
                     ground_fn=lambda x: terrain.under(x, foot)):
        feed.stop()
        px.close()
        return 1
    start = feed.current()[1].p
    if start[0] + need_x > end_x:
        print(f"The flight would end at x {100 * (start[0] + need_x):.0f} cm, past {100 * end_x:.0f} cm "
              f"(last marker - {a.end_margin:.0f} cm). Shorter --line or more markers.")
        return 1
    if a.line == "end" and start[0] + need_x > end_x - END_BUFFER_M:
        print(f"Already within 10 cm of the far end (x {100 * (end_x - END_BUFFER_M):.0f} cm): nothing to fly.")
        return 1
    x_far = (goal_x if a.line == "end" else start[0] + need_x)
    max_height = a.max_height / 100.0 if a.max_height else profile.max_between(start[0], x_far) + ABOVE_PLAN_M
    if max_height < profile.max_between(start[0], x_far) + 0.10:
        print(f"--max-height {a.max_height:.0f} cm is below the highest planned height "
              f"{100 * profile.max_between(start[0], x_far):.0f} cm + 10: raise it or lower --height.")
        return 1
    print(f"\nPLAN: take off to {a.height:.0f} cm above the surface, {what}"
          f"{', back to the start' if a.back else ''}, land.  Start {cm(start)}")
    if not terrain.flat:
        xs = np.arange(start[0], x_far + 1e-6, 0.10)
        print("      heights (gear above the FLOOR, cm) along x:  " + "  ".join(
            f"{100 * x:.0f}:{100 * profile(x):.0f}" for x in xs))
        print(f"      = {a.height:.0f} cm above each surface; climbs at <= {a.climb_rate:.0f} cm/s, starting before "
              f"each step (footprint {100 * foot:.0f} + margin {a.edge_margin:.0f} cm)")
    print(f"      lands by itself on: no marker {LAND_AFTER_S} s, EKF/markers {100 * EKF_DIFF_M:.0f} cm apart for "
          f"{EKF_DIFF_FOR_S} s, "
          f"{100 * OFF_TARGET_M:.0f} cm off the setpoint, {100 * OFF_LINE_M:.0f} cm off the line, "
          f"{100 * ABOVE_PLAN_M:.0f} cm above the plan or above {100 * max_height:.0f} cm, Ctrl+C")
    if not a.yes:
        try:
            if input("Type go and Enter to continue: ").strip().lower() != "go":
                print("Not flying.")
                return 1
        except (EOFError, KeyboardInterrupt):
            return 1

    log_path = Path(a.log) / f"line_{time.strftime('%Y%m%d_%H%M%S')}.csv" if a.log else None
    flight = Flight(feed, px, end_x, max_height, log_path, profile, terrain, foot)
    if a.sim_blind:
        t0, t1 = (float(x) for x in a.sim_blind.split(","))
        import threading

        def blind():
            time.sleep(t0)
            print(f"[sim] markers hidden for {t1 - t0:.1f} s")
            feed.blind = True
            time.sleep(t1 - t0)
            feed.blind = False
            print("[sim] markers visible again")
        threading.Thread(target=blind, daemon=True).start()
    try:
        ok = flight.fly(make_legs, wait_for_pilot=not a.sim)
    finally:
        flight.save()
        flight.summary()
    print("RESULT:", "DONE" if ok else "NOT COMPLETED")
    feed.stop()
    px.close()
    return 0 if ok else 2


if __name__ == "__main__":
    sys.exit(main())
