#!/usr/bin/env python3
"""Fly the drone slowly from A to B inside the measured room, held in place by the mocap (runs on the Pi).

    Motive -> laptop relay -> Pi (this script) --TELEM1, MAVLink--> Pixhawk (ArduCopter, GUIDED)
      1. mocap pose -> VISION_POSITION_ESTIMATE, 50 Hz, the whole time: ArduPilot's position, height and heading
      2. take-off to A's height, fly to A, hold, fly to B in a straight line, hold, land
         (smooth start and stop, at most --speed cm/s; heading held)

ALL points are in Motive's GLOBAL frame, as Motive shows them: X, Y (up = height), Z in cm from Motive's origin.
The Pixhawk's EKF works in the same frame (north = Motive +X, east = Motive +Z, down = -Y), so ArduPilot's local
position is the global position too. The room is vansh/room.json from vansh/mocap_room.py.

    python3 vansh/mocap_nav.py --listen --id 15 --check                    # bench: no arming, compares mocap/EKF/IMU
    python3 vansh/mocap_nav.py --listen --id 15 --hover 20 --height 50     # first flight: hover 20 s at Y=50 cm, land
    python3 vansh/mocap_nav.py --listen --id 15 --a 100,60,-50 --b 250,60,80
    python3 vansh/mocap_nav.py --sim --a 150,60,150 --b -50,60,50          # ArduCopter SITL (vansh/sim_nav.sh)

Start-up: checks (mocap rate, EKF = mocap, heading, tilt, inside the room), the plan is printed, you type "go",
then the PILOT flips SwC to GUIDED: that is the start signal. The script arms and takes off.

It LANDS by itself when: the mocap stops for 0.3 s, the drone leaves the room, it is more than 50 cm off its
path, the EKF disagrees with the mocap by 30 cm, or Ctrl+C. If the pilot switches out of GUIDED, the script stops
commanding at once (the pilot has it) but keeps sending the mocap, which Loiter/AltHold need.
ArduPilot itself lands if this script dies (no heartbeat for 2 s, FS_GCS_ENABLE) or the setpoints stop.
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
os.environ.setdefault("MAVLINK20", "1")
from mocap_relative import euler_zyx, motive_to_zup  # noqa: E402
import mocap_room  # noqa: E402
from mocap_room import (ROOM_FILE, Room, add_source_args, disp, fmt_cm, from_motive, load_room,  # noqa: E402
                        room_str, start_source)

T_FLIP = np.diag([1.0, -1.0, -1.0])                 # global z-up (x=X, y=-Z, z=Y) <-> NED; FLU <-> FRD body
MODE_NAMES = {0: "STABILIZE", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL", 9: "LAND",
              16: "POSHOLD", 17: "BRAKE"}
MAX_SPEED_CM_S = 30.0


# ---------------------------------------------------------------- frames
def room_to_ned(q) -> np.ndarray:
    return T_FLIP @ np.asarray(q, float)


ned_to_room = room_to_ned                           # the same flip both ways


def room_R_to_ned_rpy(R: np.ndarray) -> tuple[float, float, float]:
    """Body rotation in the room frame (FLU body) -> ArduPilot (roll, pitch, yaw) in NED (FRD body), rad."""
    yaw, pitch, roll = euler_zyx(T_FLIP @ R @ T_FLIP)
    return roll, pitch, yaw


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


# ---------------------------------------------------------------- path (tested in vansh/test_mocap_nav.py)
@dataclass
class Leg:
    """Straight line p0 -> p1 in T seconds with a minimum-jerk profile (zero speed and acceleration at both
    ends: smooth start and stop). p0 == p1: hold there for T seconds."""
    name: str
    p0: np.ndarray
    p1: np.ndarray
    T: float

    @property
    def hold(self) -> bool:
        return bool(np.allclose(self.p0, self.p1))

    def at(self, t: float) -> tuple[np.ndarray, np.ndarray]:
        """Setpoint position (m) and velocity (m/s) at t seconds into the leg."""
        if self.T <= 0 or self.hold:
            return self.p1.copy(), np.zeros(3)
        u = min(max(t / self.T, 0.0), 1.0)
        s = 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5
        ds = (30 * u ** 2 - 60 * u ** 3 + 30 * u ** 4) / self.T
        return self.p0 + (self.p1 - self.p0) * s, (self.p1 - self.p0) * ds


def move(name: str, p0, p1, v_max: float) -> Leg:
    """Leg whose top speed (half-way) is v_max: minimum-jerk peak speed = 1.875 x distance / T."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = float(np.linalg.norm(p1 - p0))
    return Leg(name, p0, p1, max(1.875 * d / v_max, 1.0))


def hold(name: str, p, seconds: float) -> Leg:
    p = np.asarray(p, float)
    return Leg(name, p, p.copy(), seconds)


def plan_ab(start, a, b, v_max: float, hold_s: float) -> list[Leg]:
    """From where the take-off ended: to A, hold, to B, hold. (Then the script lands.)"""
    legs = []
    if np.linalg.norm(np.asarray(a) - np.asarray(start)) > 0.02:
        legs.append(move("to A", start, a, v_max))
    legs += [hold("hold A", a, hold_s), move("A -> B", a, b, v_max), hold("hold B", b, hold_s)]
    return legs


def mcm(q) -> str:
    """z-up metres -> 'X, Y, Z' cm (Motive global)."""
    return ", ".join(f"{100 * v:.0f}" for v in disp(q))


def check_points(room: Room, points: dict, margin: float, top_margin: float, min_z: float) -> list[str]:
    """Problems with the requested points (empty list = all fine). min_z: height above the room's floor."""
    out = []
    for name, p in points.items():
        if p[2] - room.lo[2] < min_z:
            out.append(f"{name} (Y {100 * p[2]:.0f} cm) is only {100 * (p[2] - room.lo[2]):.0f} cm above the floor "
                       f"(Y {100 * room.lo[2]:.0f}): at least {100 * min_z:.0f} cm (--min-height)")
        if not room.contains(p, margin, top_margin):
            out.append(f"{name} ({mcm(p)} cm) is not inside the room shrunk by {100 * margin:.0f} cm at the sides "
                       f"and {100 * top_margin:.0f} cm under the ceiling. Room: {room_str(room)}")
    return out


def parse_point(s: str) -> np.ndarray:
    """'X,Y,Z' in cm, Motive global (Y up) -> z-up metres."""
    v = [float(x) for x in s.replace(" ", "").split(",")]
    if len(v) != 3:
        raise argparse.ArgumentTypeError("give X,Y,Z in cm as Motive shows them (Y = height), e.g. 100,60,-50")
    return from_motive(np.array(v) / 100.0)


# ---------------------------------------------------------------- mocap -> Pixhawk
class MocapFeed:
    """Mocap samples of the drone -> room frame; every 1/vision_hz s one goes to the Pixhawk."""

    def __init__(self, body_id: int, room: Room | None, sender, vision_hz: float = 50.0):
        self.body_id, self.room, self.sender = body_id, room, sender
        self.period = 1.0 / vision_hz
        self.lock = threading.Lock()
        self.latest = None                                  # (t, q, R) in the room frame
        self.raw: list = []                                 # (p, R) Motive z-up, kept until a room is set
        self.count = 0
        self.sent = 0
        self._last_sent = 0.0

    def set_room(self, room: Room):
        with self.lock:
            self.room = room

    def on_rigid_body(self, body_id, position, rotation, valid: bool = True):
        if body_id != self.body_id or not valid or not any(position):
            return
        t = time.monotonic()
        p, R = motive_to_zup(position, rotation)
        with self.lock:
            self.count += 1
            room = self.room
            if room is None:
                self.raw.append((p, R))
                return
        q, Rr = room.to_room(p, R)
        with self.lock:
            self.latest = (t, q, Rr)
            send = t - self._last_sent >= self.period * 0.95
            if send:
                self._last_sent = t
                self.sent += 1
        if send:
            self.sender(t, q, Rr)

    def current(self):
        """(age_s, q, R) in the room frame, or None."""
        with self.lock:
            return None if self.latest is None else (time.monotonic() - self.latest[0], *self.latest[1:])


class Pixhawk:
    """ArduCopter over MAVLink, through the repo's flight/bridge.py (heartbeat for ArduPilot's GCS failsafe,
    EKF origin, arming, GUIDED, take-off, land). Everything here is in ROOM coordinates."""

    def __init__(self, url: str, sim: bool):
        from flight.bridge import MODE_GUIDED, MODE_LAND, MavlinkBridge
        from pymavlink import mavutil
        self.mavutil = mavutil
        self.GUIDED, self.LAND = MODE_GUIDED, MODE_LAND
        self.b = MavlinkBridge(url, rate_hz=20.0, ground_truth=sim, truth_for_control=False,
                               heartbeat_timeout_s=30.0)
        L = mavutil.mavlink
        self.pos_vel_mask = (L.POSITION_TARGET_TYPEMASK_AX_IGNORE | L.POSITION_TARGET_TYPEMASK_AY_IGNORE
                             | L.POSITION_TARGET_TYPEMASK_AZ_IGNORE | L.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE)
        self.t0 = time.monotonic()
        # EKF height minus mocap height (m). ArduPilot's local height can sit a constant amount off the vision
        # height (EKF origin set while the height still came from the drifting barometer). Measured in preflight(),
        # then frozen: ekf() reports in the mocap's height and send_target() aims in the EKF's.
        self.z_off = 0.0

    def send_vision(self, t: float, q, R):
        n = room_to_ned(q)
        roll, pitch, yaw = room_R_to_ned_rpy(R)
        self.b.m.mav.vision_position_estimate_send(int(t * 1e6), n[0], n[1], n[2], roll, pitch, yaw)

    def ekf(self):
        """(age_s, position in the room frame) from LOCAL_POSITION_NED, or None."""
        with self.b._lock:
            pos, t = self.b._pos, self.b._pos_t
        return None if not t else (time.monotonic() - t, ned_to_room(pos) - np.array([0.0, 0.0, self.z_off]))

    def attitude(self) -> tuple[float, float, float]:
        """IMU / EKF (roll, pitch, yaw) in NED, rad."""
        return self.b.attitude_rpy()

    def send_target(self, q, v, yaw_ned: float):
        n, vn = room_to_ned(np.asarray(q, float) + np.array([0.0, 0.0, self.z_off])), room_to_ned(v)
        self.b.m.mav.set_position_target_local_ned_send(
            int((time.monotonic() - self.t0) * 1000), self.b.m.target_system, self.b.m.target_component,
            self.mavutil.mavlink.MAV_FRAME_LOCAL_NED, self.pos_vel_mask,
            n[0], n[1], n[2], vn[0], vn[1], vn[2], 0, 0, 0, yaw_ned, 0)

    def mode(self) -> int:
        return self.b.mode()

    def mode_name(self) -> str:
        m = self.mode()
        return MODE_NAMES.get(m, f"mode {m}")

    def armed(self) -> bool:
        return self.b.armed()

    def close(self):
        self.b.close()


# ---------------------------------------------------------------- pre-flight checks
def preflight(feed: MocapFeed, px: Pixhawk, room: Room, check_only: bool, timeout_s: float = 90.0) -> bool:
    """Wait until everything agrees for 2 s. check_only: keep printing (bench test) until Ctrl+C."""
    t0, ok_since, last_n, last_t = time.monotonic(), None, feed.count, time.monotonic()
    rate = 0.0
    dz_hist: list[float] = []                              # raw EKF - mocap height, last 2 s
    while True:
        time.sleep(0.5)
        now = time.monotonic()
        rate, last_n, last_t = (feed.count - last_n) / (now - last_t), feed.count, now
        m, e = feed.current(), px.ekf()
        roll_i, pitch_i, yaw_e = px.attitude()
        problems = []
        if m is None or m[0] > 0.1:
            problems.append("no mocap for the drone")
            line = f"mocap {rate:4.0f} Hz | waiting for the drone's rigid body"
        else:
            age, q, R = m
            roll_m, pitch_m, yaw_m = room_R_to_ned_rpy(R)
            if rate < 30:
                problems.append(f"mocap only {rate:.0f} Hz (need >= 30)")
            if not (np.all(q >= room.lo - 0.1) and np.all(q <= room.hi + 0.1)):
                problems.append("drone is outside the room")
            line = f"mocap {rate:4.0f} Hz | drone {fmt_cm(q)} yaw {math.degrees(-yaw_m):6.1f}"
            if e is None or e[0] > 0.5:
                problems.append("no position from the EKF yet")
                line += " | EKF: none yet"
            else:
                dz_hist = (dz_hist + [float(e[1][2] + px.z_off - q[2])])[-4:]
                px.z_off = float(np.median(dz_hist))
                spread = max(dz_hist) - min(dz_hist)
                e_corr = e[1] + np.array([0.0, 0.0, dz_hist[-1] - px.z_off])   # newest sample, offset removed
                diff = float(np.linalg.norm(e_corr - q))
                dyaw = math.degrees(wrap(yaw_e - yaw_m))
                line += (f" | EKF off by {100 * diff:5.1f} cm (+ height offset {100 * px.z_off:5.1f}), "
                         f"yaw {dyaw:5.1f} deg")
                if len(dz_hist) < 4 or spread > 0.03:
                    problems.append(f"EKF height offset not steady yet ({100 * spread:.0f} cm)")
                if abs(px.z_off) > 1.0:
                    problems.append(f"EKF height offset {100 * px.z_off:.0f} cm is too big: reboot the Pixhawk")
                if diff > 0.05:
                    problems.append(f"EKF position {100 * diff:.0f} cm from the mocap")
                if abs(dyaw) > 5:
                    problems.append(f"EKF heading {dyaw:.0f} deg from the mocap")
            dr, dp = math.degrees(wrap(roll_i - roll_m)), math.degrees(wrap(pitch_i - pitch_m))
            line += f" | tilt IMU-mocap roll {dr:5.1f} pitch {dp:5.1f} deg"
            if abs(dr) > 5 or abs(dp) > 5:
                problems.append("IMU tilt differs from the mocap tilt (rigid body axes not the drone's?)")
        print(f"{line} | {px.mode_name()}{' ARMED' if px.armed() else ''} | "
              f"{'OK' if not problems else 'WAIT: ' + '; '.join(problems)}")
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
    def __init__(self, feed: MocapFeed, px: Pixhawk, room: Room, log_path: Path | None):
        self.feed, self.px, self.room = feed, px, room
        self.rows: list = []
        self.log_path = log_path
        self.t0 = time.monotonic()

    def log(self, phase: str, q, e, target):
        def cm(v):
            return ["", "", ""] if v is None else [f"{100 * x:.2f}" for x in disp(v)]
        self.rows.append([f"{time.monotonic() - self.t0:.3f}", phase, self.px.mode_name(), int(self.px.armed()),
                          *cm(q), *cm(e), *cm(target)])

    def save(self):
        if not self.log_path or not self.rows:
            return
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        with open(self.log_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "phase", "mode", "armed", "mocap_X_cm", "mocap_Y_cm", "mocap_Z_cm",   # Motive global
                        "ekf_X_cm", "ekf_Y_cm", "ekf_Z_cm", "target_X_cm", "target_Y_cm", "target_Z_cm"])
            w.writerows(self.rows)
        print(f"Log: {self.log_path}")

    def danger(self, target) -> str | None:
        """A reason to land now, or None."""
        m, e = self.feed.current(), self.px.ekf()
        if m is None or m[0] > 0.3:
            return "mocap lost for more than 0.3 s"
        q = m[1]
        if not (np.all(q >= self.room.lo - np.array([0.1, 0.1, 0.2])) and np.all(q <= self.room.hi + 0.1)):
            return "drone left the room"
        if e is not None and np.linalg.norm(e[1] - q) > 0.3:
            return "EKF and mocap disagree by more than 30 cm"
        if target is not None and np.linalg.norm(q - target) > 0.5:
            return "more than 50 cm off the planned path"
        return None

    def land(self, why: str):
        print(f"!! LANDING: {why}")
        self.px.b.land()

    def wait_until_disarmed(self, phase: str, timeout_s: float = 60.0):
        """Keep the mocap going (the feed thread does) and log until the drone is disarmed."""
        t_end = time.monotonic() + timeout_s
        last_print = 0.0
        while self.px.armed() and time.monotonic() < t_end:
            m, e = self.feed.current(), self.px.ekf()
            self.log(phase, None if m is None else m[1], None if e is None else e[1], None)
            if phase == "land" and self.px.mode() != self.px.LAND and self.px.mode() != self.px.GUIDED:
                phase = "pilot"
                print(f"Pilot switched to {self.px.mode_name()}: the pilot has the drone.")
            if time.monotonic() - last_print > 1.0 and m is not None:
                last_print = time.monotonic()
                print(f"[{phase}] {self.px.mode_name()} {fmt_cm(m[1])}")
            time.sleep(0.05)
        print("Disarmed." if not self.px.armed() else "Still armed after the timeout: the pilot must land/disarm.")

    def fly(self, takeoff_alt: float, make_legs, wait_for_pilot: bool) -> bool:
        """Arm, take off, fly the legs (make_legs(start) -> [Leg]), land. Returns True if every leg was flown."""
        px = self.px
        if wait_for_pilot:
            print("\n>>> PILOT: flip SwC to GUIDED to start (Ctrl+C here to cancel) <<<")
            while px.mode() != px.GUIDED:
                if self.danger(None):
                    print(f"Not starting: {self.danger(None)}")
                    return False
                time.sleep(0.1)
            print("GUIDED: starting.")
        else:
            px.b.start_guided()
        try:
            px.b.arm()
        except RuntimeError as err:
            print(f"Arming refused: {err}")
            return False
        yaw_hold = px.attitude()[2]
        z0 = self.feed.current()[1][2]
        print(f"Armed. Taking off to {100 * takeoff_alt:.0f} cm above where it sits ...")
        px.b.takeoff(takeoff_alt)
        phase, legs, k, t_leg, target = "takeoff", None, 0, 0.0, None
        t_phase = time.monotonic()
        completed = False
        try:
            while True:
                m, e = self.feed.current(), px.ekf()
                q = None if m is None else m[1]
                if not px.armed():
                    print("Disarmed in flight (kill switch?).")
                    break
                if px.mode() != px.GUIDED:
                    print(f"Pilot switched to {px.mode_name()}: stopped commanding, the pilot has the drone.")
                    self.log("pilot", q, None if e is None else e[1], None)
                    self.wait_until_disarmed("pilot")
                    return False
                why = self.danger(target)
                if why:
                    self.land(why)
                    self.wait_until_disarmed("land")
                    return False
                now = time.monotonic()
                if phase == "takeoff":
                    if q[2] - z0 >= 0.85 * takeoff_alt:
                        legs = make_legs(q.copy())
                        phase, k, t_leg = "legs", 0, now
                        print(f"At {100 * (q[2] - z0):.0f} cm. Path: " +
                              " | ".join(f"{L.name} {L.T:.0f} s" for L in legs))
                    elif now - t_phase > 20:
                        self.land("take-off did not reach the height in 20 s")
                        self.wait_until_disarmed("land")
                        return False
                if phase == "legs":
                    leg = legs[k]
                    if now - t_leg >= leg.T:
                        if leg.hold:
                            err = np.linalg.norm(q - leg.p1)
                            print(f"   {leg.name}: done, {100 * err:.1f} cm from the point")
                        k, t_leg = k + 1, now
                        if k == len(legs):
                            completed = True
                            print("Path done. Landing.")
                            px.b.land()
                            break
                        leg = legs[k]
                        print(f"-> {leg.name}" + ("" if leg.hold else
                                                  f" ({100 * np.linalg.norm(leg.p1 - leg.p0):.0f} cm, {leg.T:.0f} s)"))
                    target, vel = leg.at(now - t_leg)
                    px.send_target(target, vel, yaw_hold)
                self.log(phase if phase != "legs" else legs[k].name, q, None if e is None else e[1], target)
                time.sleep(0.05)
        except KeyboardInterrupt:
            self.land("Ctrl+C")
        self.wait_until_disarmed("land")
        return completed

    def summary(self):
        """Per leg: how far the mocap position was from the setpoint."""
        by: dict[str, list[float]] = {}
        for r in self.rows:
            if r[4] and r[10]:
                d = math.dist([float(x) for x in r[4:7]], [float(x) for x in r[10:13]])
                by.setdefault(r[1], []).append(d)
        if by:
            print("\nDistance from the setpoint (cm):  leg: mean / max")
            for name, d in by.items():
                print(f"   {name:8s}: {np.mean(d):5.1f} / {np.max(d):5.1f}")


# ---------------------------------------------------------------- command line
def main():
    ap = argparse.ArgumentParser(description="Fly slowly from A to B in the measured room, held by the mocap.")
    add_source_args(ap)
    ap.add_argument("--sim", action="store_true", help="ArduCopter SITL: fake mocap from the simulator's truth")
    ap.add_argument("--pixhawk", help="MAVLink connection (default /dev/serial0,115200; --sim: tcp:127.0.0.1:5760)")
    ap.add_argument("--room", default=str(ROOM_FILE), help="room file from mocap_room.py")
    ap.add_argument("--sim-room", default="400,250,300",
                    help="--sim: room size along X, Y (height), Z in cm, centred on the start spot")
    ap.add_argument("--a", type=parse_point, help="point A: X,Y,Z in cm, Motive global (Y = height)")
    ap.add_argument("--b", type=parse_point, help="point B: X,Y,Z in cm, Motive global (Y = height)")
    ap.add_argument("--hover", type=float, metavar="SECONDS", help="only take off, hover in place, land")
    ap.add_argument("--height", type=float, default=50.0,
                    help="--hover: Y to hover at, cm (from the marked 0,0,0 if room.json has one; default 50)")
    ap.add_argument("--speed", type=float, default=15.0, help=f"top speed, cm/s (default 15, max {MAX_SPEED_CM_S:.0f})")
    ap.add_argument("--hold", type=float, default=3.0, help="seconds to hold at A and at B (default 3)")
    ap.add_argument("--margin", type=float, default=30.0, help="keep A/B this far from the room's sides, cm")
    ap.add_argument("--top-margin", type=float, default=30.0, help="keep A/B this far under the ceiling, cm")
    ap.add_argument("--min-height", type=float, default=30.0, help="A/B at least this high, cm (default 30)")
    ap.add_argument("--check", action="store_true", help="bench test: stream the mocap, compare, never arm")
    ap.add_argument("--yes", action="store_true", help="don't ask for 'go' (SITL)")
    ap.add_argument("--vision-hz", type=float, default=50.0, help="positions sent to the Pixhawk per second")
    ap.add_argument("--log", default=str(HERE / "logs"), help="folder for the flight log CSV ('' = none)")
    a = ap.parse_args()

    if a.sim:
        if a.server or a.listen is not None:
            ap.error("--sim takes the mocap from the simulator: no --server / --listen")
    elif sum([bool(a.server), a.listen is not None]) != 1:
        ap.error("give --listen (laptop relay) or --server <Motive PC IP>")
    jobs = [a.check, a.hover is not None, a.a is not None or a.b is not None]
    if sum(jobs) != 1:
        ap.error("give one of: --check | --hover SECONDS | --a x,y,z --b x,y,z")
    if jobs[2] and (a.a is None or a.b is None):
        ap.error("give both --a and --b")
    if not 0 < a.speed <= MAX_SPEED_CM_S:
        ap.error(f"--speed must be between 0 and {MAX_SPEED_CM_S:.0f} cm/s")
    url = a.pixhawk or ("tcp:127.0.0.1:5760" if a.sim else "/dev/serial0,115200")
    v_max, margin, top, min_z = a.speed / 100, a.margin / 100, a.top_margin / 100, a.min_height / 100

    room = None
    if not a.sim:
        if not Path(a.room).exists():
            sys.exit(f"{a.room} not found: measure the room first (python3 vansh/mocap_room.py ...)")
        room = load_room(Path(a.room))
        z0 = from_motive(mocap_room.DISPLAY_ZERO)          # typed points are from the marked 0,0,0
        if a.a is not None:
            a.a, a.b = a.a + z0, a.b + z0
        a.height += 100 * mocap_room.DISPLAY_ZERO[1]
        if mocap_room.DISPLAY_ZERO.any():
            print(f"Coordinates are from the marked 0,0,0 (Motive X {100 * mocap_room.DISPLAY_ZERO[0]:.1f} "
                  f"Y {100 * mocap_room.DISPLAY_ZERO[1]:.1f} Z {100 * mocap_room.DISPLAY_ZERO[2]:.1f} cm), "
                  f"Motive's axes, cm.")
        pts = {"A": a.a, "B": a.b} if jobs[2] else {}
        bad = check_points(room, pts, margin, top, min_z)
        if bad:
            sys.exit("Not flying:\n  " + "\n  ".join(bad))

    print(f"Connecting to the Pixhawk on {url} ...")
    px = Pixhawk(url, a.sim)
    feed = MocapFeed(a.id, room, px.send_vision, a.vision_hz)
    natnet = None
    if a.sim:
        from sim_mocap import start_sim_mocap
        start_sim_mocap(px.b, feed.on_rigid_body, a.id)
    else:
        natnet = start_source(a, feed.on_rigid_body)

    def leave(code: int):
        sys.stdout.flush()
        if natnet is not None:
            natnet.stop_threads = True
        px.close()
        os._exit(code)                                     # NatNet SDK threads would keep Python alive

    if a.sim:                                              # room centred on the simulated drone's start spot
        t_end = time.monotonic() + 10
        while len(feed.raw) < 50 and time.monotonic() < t_end:
            time.sleep(0.05)
        if len(feed.raw) < 50:
            print("No simulated mocap (SIM_STATE)?")
            leave(1)
        c = np.mean([r[0] for r in feed.raw[:50]], axis=0)
        sx, sy, sz = (float(v) / 100 for v in a.sim_room.split(","))
        room = Room((0, 0, 0), 0.0, c - [sx / 2, sz / 2, 0], c + [sx / 2, sz / 2, sy])   # GLOBAL frame
        feed.set_room(room)
        bad = check_points(room, {"A": a.a, "B": a.b} if jobs[2] else {}, margin, top, min_z)
        if bad:
            print("Not flying:\n  " + "\n  ".join(bad))
            leave(1)
        print(f"SIM: drone starts at {fmt_cm(c)}")

    print(f"Room (Motive global): {room_str(room)}. Streaming the mocap to the Pixhawk at {a.vision_hz:.0f} Hz. "
          f"Checks:")
    try:
        if not preflight(feed, px, room, a.check):
            leave(1)
    except KeyboardInterrupt:
        leave(0)

    m = feed.current()
    start = m[1]
    if jobs[2]:
        alt = float(a.a[2] - start[2])
        legs_fn = lambda q: plan_ab(q, a.a, a.b, v_max, a.hold)   # noqa: E731
        what = (f"from {mcm(start)} take off to Y {100 * a.a[2]:.0f} cm, fly to A ({mcm(a.a)}), hold {a.hold:.0f} s, "
                f"fly to B ({mcm(a.b)}), hold {a.hold:.0f} s, land at B. Top speed {a.speed:.0f} cm/s. "
                f"(X, Y, Z cm, Motive global)")
    else:
        h = a.height / 100
        if not room.contains((start[0], start[1], h), 0.0, top):
            print(f"--height {a.height:.0f} cm is too close to the ceiling.")
            leave(1)
        alt = min(h - float(start[2]), 0.3)                 # short take-off, then a slow mocap-guided climb
        top_p, low_p = (start[0], start[1], h), (start[0], start[1], float(start[2]) + 0.15)
        legs_fn = lambda q: [move("climb", q, top_p, v_max), hold("hover", top_p, a.hover),   # noqa: E731
                             move("descend", top_p, low_p, v_max), hold("settle", low_p, 1.0)]
        what = (f"take off ~{100 * alt:.0f} cm, climb slowly straight up to Y {mcm(top_p).split(', ')[1]} cm, "
                f"hover {a.hover:.0f} s, come down slowly to 15 cm, land on the start spot ({mcm(start)}). "
                f"Top speed {a.speed:.0f} cm/s.")
    print(f"\nPLAN: {what}")
    if not a.yes and not a.sim:
        try:
            if input('Type "go" + Enter to continue (anything else cancels): ').strip().lower() != "go":
                leave(0)
        except (EOFError, KeyboardInterrupt):
            leave(0)

    log_path = Path(a.log) / time.strftime("nav_%Y%m%d_%H%M%S.csv") if a.log else None
    fl = Flight(feed, px, room, log_path)
    try:
        ok = fl.fly(max(alt, 0.2), legs_fn, wait_for_pilot=not a.sim)
    finally:
        fl.save()
    fl.summary()
    print("RESULT:", "DONE" if ok else "ABORTED")
    leave(0 if ok else 2)


if __name__ == "__main__":
    main()
