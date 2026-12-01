#!/usr/bin/env python3
"""Take off, move 1 m to the right, land. ArduCopter GUIDED mode, run on the Raspberry Pi 4.

Wiring (README.md): Pixhawk TELEM2 <-> Pi UART0 (/dev/serial0), MicoAir MTF-01 <-> Pi UART3.
There is no GPS indoors, so ArduPilot can only hold and change position with the optical flow.
This script forwards the MTF-01's flow AND its ToF range to the Pixhawk (the flow needs the height).

    python3 takeoff_right_land.py --mtf01 /dev/ttyAMA3,115200 --check     # sensors only, never arms
    python3 takeoff_right_land.py --mtf01 /dev/ttyAMA3,115200 --dist 0    # take off, hover, land
    python3 takeoff_right_land.py --mtf01 /dev/ttyAMA3,115200             # take off, 1 m right, land

"Right" is the drone's right side at the moment it is armed. The heading is held the whole flight.
Pilot takeover at any time: flip the mode switch (AltHold). The script sees the mode change and stops
sending anything. Ctrl+C (or any error) while flying in GUIDED switches the drone to LAND.
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import sys
import threading
import time

os.environ.setdefault("MAVLINK20", "1")   # MAVLink 2: OPTICAL_FLOW flow_rate_x/y, DISTANCE_SENSOR signal_quality
from pymavlink import mavutil  # noqa: E402

M = mavutil.mavlink
MODE_NAMES = {0: "STABILIZE", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL", 9: "LAND"}
GUIDED, LAND = 4, 9
# Indoor EKF origin (any fixed point works; only the local position is used). Ignored if a GPS set one.
ORIGIN_LAT_E7, ORIGIN_LON_E7, ORIGIN_ALT_MM = 174_457_000, 783_486_000, 500_000
# SET_POSITION_TARGET_LOCAL_NED: use position + yaw, ignore velocity, acceleration and yaw rate.
POS_YAW_MASK = (M.POSITION_TARGET_TYPEMASK_VX_IGNORE | M.POSITION_TARGET_TYPEMASK_VY_IGNORE
                | M.POSITION_TARGET_TYPEMASK_VZ_IGNORE | M.POSITION_TARGET_TYPEMASK_AX_IGNORE
                | M.POSITION_TARGET_TYPEMASK_AY_IGNORE | M.POSITION_TARGET_TYPEMASK_AZ_IGNORE
                | M.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE)
EKF_REL_POS = M.EKF_POS_HORIZ_REL | M.EKF_PRED_POS_HORIZ_REL


class PilotTookOver(Exception):
    """The mode changed (RC switch, QGC, failsafe) or the drone disarmed: stop commanding."""


class Autopilot:
    """MAVLink link to ArduCopter: state from a reader thread, a 1 Hz heartbeat, and the commands we need."""

    def __init__(self, url: str, sysid: int = 245):
        self.m = mavutil.mavlink_connection(url, source_system=sysid,
                                            source_component=M.MAV_COMP_ID_ONBOARD_COMPUTER)
        self._tx = threading.Lock()              # three threads send (main, heartbeat, MTF-01 forwarder)
        raw_send = self.m.mav.send

        def locked_send(*a, **kw):
            with self._tx:
                return raw_send(*a, **kw)
        self.m.mav.send = locked_send
        print(f"waiting for the Pixhawk heartbeat on {url} ...")
        hb = self.m.wait_heartbeat(timeout=30)
        if hb is None:
            raise TimeoutError(f"no heartbeat on {url}: wiring, baud rate (SERIAL2_BAUD) or SERIAL2_PROTOCOL 2?")
        print(f"connected to system {self.m.target_system}")
        self.t0 = time.monotonic()
        self._lock = threading.Lock()
        self.mode = hb.custom_mode
        self.armed = bool(hb.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
        self.pos = None                          # (north, east, down) metres, EKF local frame
        self.pos_t = 0.0
        self.yaw = 0.0
        self.ekf_flags = 0
        self.volt = float("nan")
        self.acks = {}                           # command id -> MAV_RESULT
        self._running = True
        self.m.mav.set_gps_global_origin_send(self.m.target_system, ORIGIN_LAT_E7, ORIGIN_LON_E7,
                                              ORIGIN_ALT_MM, int(time.time() * 1e6))
        for msg_id, hz in ((M.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 20), (M.MAVLINK_MSG_ID_ATTITUDE, 20),
                           (M.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 2), (M.MAVLINK_MSG_ID_SYS_STATUS, 2)):
            self.command(M.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / hz)
        threading.Thread(target=self._reader, daemon=True).start()
        threading.Thread(target=self._heartbeat, daemon=True).start()

    # ---- threads ----
    def _reader(self):
        while self._running:
            msg = self.m.recv_match(blocking=True, timeout=0.5)
            if msg is None:
                continue
            typ = msg.get_type()
            with self._lock:
                if typ == "HEARTBEAT":
                    if msg.get_srcSystem() == self.m.target_system and msg.get_srcComponent() == 1 \
                            and msg.autopilot != M.MAV_AUTOPILOT_INVALID:
                        self.armed = bool(msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
                        self.mode = msg.custom_mode
                elif typ == "LOCAL_POSITION_NED":
                    self.pos, self.pos_t = (msg.x, msg.y, msg.z), time.monotonic()
                elif typ == "ATTITUDE":
                    self.yaw = msg.yaw
                elif typ == "EKF_STATUS_REPORT":
                    self.ekf_flags = msg.flags
                elif typ == "SYS_STATUS":
                    self.volt = msg.voltage_battery / 1000.0
                elif typ == "COMMAND_ACK":
                    self.acks[msg.command] = msg.result
                    if msg.result != M.MAV_RESULT_ACCEPTED and msg.command != M.MAV_CMD_SET_MESSAGE_INTERVAL:
                        print(f"[AP] command {msg.command} refused (result {msg.result})")
            if typ == "STATUSTEXT":
                print(f"[AP] {msg.text}")

    def _heartbeat(self):
        while self._running:
            self.m.mav.heartbeat_send(M.MAV_TYPE_ONBOARD_CONTROLLER, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            time.sleep(1.0)

    def close(self):
        self._running = False
        time.sleep(0.6)
        self.m.close()

    # ---- state ----
    def snapshot(self):
        with self._lock:
            return dict(mode=self.mode, armed=self.armed, pos=self.pos, pos_age=time.monotonic() - self.pos_t,
                        yaw=self.yaw, ekf=self.ekf_flags, volt=self.volt)

    def mode_name(self, mode=None):
        mode = self.mode if mode is None else mode
        return MODE_NAMES.get(mode, str(mode))

    # ---- commands ----
    def command(self, cmd, *params):
        p = list(params) + [0] * (7 - len(params))
        with self._lock:
            self.acks.pop(cmd, None)
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component, cmd, 0, *p)

    def wait_ack(self, cmd, timeout=2.0):
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            with self._lock:
                if cmd in self.acks:
                    return self.acks[cmd]
            time.sleep(0.05)
        return None

    def set_mode(self, mode, timeout=5.0):
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            self.command(M.MAV_CMD_DO_SET_MODE, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode)
            for _ in range(20):
                if self.mode == mode:
                    return
                time.sleep(0.05)
        raise RuntimeError(f"ArduPilot refused mode {MODE_NAMES.get(mode, mode)} (see the [AP] messages above)")

    def arm(self, timeout=6.0):
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            self.command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            for _ in range(40):
                if self.armed:
                    return
                time.sleep(0.05)
        raise RuntimeError("arming refused (kill switch on? PreArm messages above)")

    def takeoff(self, alt_m):
        self.command(M.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt_m)
        if self.wait_ack(M.MAV_CMD_NAV_TAKEOFF) != M.MAV_RESULT_ACCEPTED:
            raise RuntimeError("take-off refused")

    def goto_ned(self, n, e, d, yaw):
        self.m.mav.set_position_target_local_ned_send(
            int((time.monotonic() - self.t0) * 1000), self.m.target_system, self.m.target_component,
            M.MAV_FRAME_LOCAL_NED, POS_YAW_MASK, n, e, d, 0, 0, 0, 0, 0, 0, yaw, 0)


class Mtf01:
    """Reads the MTF-01 (MAVLink output, 115200) and forwards its flow and ToF range to the Pixhawk.
    Handles both MTF-01 output styles: OPTICAL_FLOW_RAD (integrated angles, converted to rates) and OPTICAL_FLOW."""

    def __init__(self, url: str, ap: Autopilot):
        dev, _, baud = url.partition(",")
        self.src = mavutil.mavlink_connection(dev, baud=int(baud or 115200), source_system=1,
                                              source_component=M.MAV_COMP_ID_PERIPHERAL)
        self.ap = ap
        self.flow_times = []                     # forwarded flow messages in the last second (rate check)
        self.flow_quality = 0
        self.tof = None                          # (monotonic time, metres)
        self._lock = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    def _ms(self):
        return int((time.monotonic() - self.ap.t0) * 1000)

    def _run(self):
        out = self.ap.m.mav
        while True:
            msg = self.src.recv_match(type=["OPTICAL_FLOW_RAD", "OPTICAL_FLOW", "DISTANCE_SENSOR"],
                                      blocking=True, timeout=0.5)
            if msg is None:
                continue
            typ = msg.get_type()
            if typ == "OPTICAL_FLOW_RAD":
                if msg.integration_time_us <= 0:
                    continue
                dt = msg.integration_time_us * 1e-6
                # ground_distance -1: the height comes from the rangefinder (DISTANCE_SENSOR below)
                out.optical_flow_send(msg.time_usec, msg.sensor_id, 0, 0, 0.0, 0.0, msg.quality, -1.0,
                                      flow_rate_x=msg.integrated_x / dt, flow_rate_y=msg.integrated_y / dt)
                self._flow(msg.quality)
            elif typ == "OPTICAL_FLOW":
                out.optical_flow_send(msg.time_usec, msg.sensor_id, msg.flow_x, msg.flow_y, msg.flow_comp_m_x,
                                      msg.flow_comp_m_y, msg.quality, -1.0,
                                      flow_rate_x=getattr(msg, "flow_rate_x", 0.0),
                                      flow_rate_y=getattr(msg, "flow_rate_y", 0.0))
                self._flow(msg.quality)
            else:  # DISTANCE_SENSOR: send it as a downward rangefinder (RNGFND1_TYPE 10, RNGFND1_ORIENT 25)
                out.distance_sensor_send(self._ms(), msg.min_distance, msg.max_distance, msg.current_distance,
                                         msg.type, 0, M.MAV_SENSOR_ROTATION_PITCH_270, 255,
                                         signal_quality=getattr(msg, "signal_quality", 0))
                with self._lock:
                    self.tof = (time.monotonic(), msg.current_distance / 100.0)

    def _flow(self, quality):
        now = time.monotonic()
        with self._lock:
            self.flow_quality = quality
            self.flow_times = [t for t in self.flow_times if now - t < 1.0] + [now]

    def status(self):
        """(flow messages per second, flow quality 0-255, ToF metres or None if stale)."""
        now = time.monotonic()
        with self._lock:
            rate = sum(1 for t in self.flow_times if now - t < 1.0)
            tof = self.tof[1] if self.tof and now - self.tof[0] < 1.0 else None
            return rate, self.flow_quality, tof


# ---------------------------------------------------------------------------------------------------
def problems(ap, mtf, min_volt):
    """Reasons not to arm (empty list = ready)."""
    s = ap.snapshot()
    out = []
    if s["armed"]:
        out.append("already armed")
    if s["pos"] is None or s["pos_age"] > 1.0:
        out.append("no local position from the EKF (EKF origin / flow / compass?)")
    if not s["ekf"] & EKF_REL_POS:
        out.append(f"EKF has no relative horizontal position (flags 0x{s['ekf']:x})")
    if not s["volt"] >= min_volt:
        out.append(f"battery {s['volt']:.2f} V < {min_volt} V (charge it, or no battery plugged in)")
    if mtf is not None:
        rate, quality, tof = mtf.status()
        if rate < 5:
            out.append(f"MTF-01 flow {rate}/s (expected ~50/s: port, wiring, MAVLink output mode?)")
        if tof is None:
            out.append("no MTF-01 ToF range")
    return out


def status_line(ap, mtf, start=None, yaw0=0.0):
    s = ap.snapshot()
    line = f"{ap.mode_name(s['mode']):9s} {'ARMED' if s['armed'] else 'disarmed':8s} {s['volt']:5.2f} V"
    if s["pos"] is not None:
        n, e, d = s["pos"]
        if start is not None:                    # relative to the start, in the start heading's frame
            dn, de = n - start[0], e - start[1]
            fwd = math.cos(yaw0) * dn + math.sin(yaw0) * de
            right = -math.sin(yaw0) * dn + math.cos(yaw0) * de
            line += f" | fwd {fwd:+5.2f} right {right:+5.2f} up {start[2] - d:+5.2f} m"
        line += f" yaw {math.degrees(s['yaw']):6.1f}"
    if mtf is not None:
        rate, quality, tof = mtf.status()
        line += f" | flow {rate:3d}/s q{quality:3d} tof {'--' if tof is None else f'{tof:.2f}'}"
    return line


def check(ap, mtf, seconds, min_volt):
    """Never arms. Prints the state twice a second: carry the drone by hand to see the position follow."""
    time.sleep(2.0)
    s = ap.snapshot()
    start, yaw0 = s["pos"], s["yaw"]
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        print(status_line(ap, mtf, start, yaw0))
        time.sleep(0.5)
    p = problems(ap, mtf, min_volt)
    print("READY to fly" if not p else "NOT ready:\n  - " + "\n  - ".join(p))


class Flight:
    def __init__(self, ap, mtf, args):
        self.ap, self.mtf, self.a = ap, mtf, args
        self.rows = []
        self.phase = "start"
        self.expected_mode = GUIDED

    def tick(self):
        """Log one row and stop if the pilot (or a failsafe) took the drone away from us."""
        s = self.ap.snapshot()
        n, e, d = s["pos"] if s["pos"] else (math.nan,) * 3
        tof = self.mtf.status()[2] if self.mtf else None
        self.rows.append([f"{time.monotonic() - self.ap.t0:.2f}", self.phase, self.ap.mode_name(s["mode"]),
                          int(s["armed"]), f"{n:.3f}", f"{e:.3f}", f"{d:.3f}", f"{math.degrees(s['yaw']):.1f}",
                          "" if tof is None else f"{tof:.3f}", f"{s['volt']:.2f}"])
        if not s["armed"]:
            raise PilotTookOver("the drone disarmed")
        if s["mode"] != self.expected_mode:
            raise PilotTookOver(f"mode changed to {self.ap.mode_name(s['mode'])}")

    def run(self):
        ap, a = self.ap, self.a
        s = ap.snapshot()
        n0, e0, d0 = s["pos"]
        yaw0 = s["yaw"]
        start = (n0, e0, d0)
        hover_d = d0 - a.alt
        # The drone's right side at arming, in north/east: (-sin yaw, cos yaw).
        tn, te = n0 - math.sin(yaw0) * a.dist, e0 + math.cos(yaw0) * a.dist

        self.phase = "guided"
        ap.set_mode(GUIDED)
        self.phase = "arm"
        ap.arm()
        print("armed")
        self.phase = "takeoff"
        ap.takeoff(a.alt)
        print(f"taking off to {a.alt:.2f} m")
        t_end = time.monotonic() + 25.0
        while ap.snapshot()["pos"][2] > hover_d + 0.10:
            self.tick()
            if time.monotonic() > t_end:
                raise RuntimeError("take-off did not reach the height in 25 s")
            time.sleep(0.1)
        print(status_line(ap, self.mtf, start, yaw0))

        self.phase = "hover"
        self._hold(3.0, None)
        print(status_line(ap, self.mtf, start, yaw0))

        if a.dist > 0:
            self.phase = "move"
            print(f"moving {a.dist:.2f} m right")
            t_end = time.monotonic() + 20.0
            t_close = None
            while True:
                ap.goto_ned(tn, te, hover_d, yaw0)
                self.tick()
                n, e, _ = ap.snapshot()["pos"]
                err = math.hypot(tn - n, te - e)
                t_close = (t_close or time.monotonic()) if err < 0.15 else None
                if t_close and time.monotonic() - t_close > 1.0:
                    break
                if time.monotonic() > t_end:
                    print(f"target not reached in 20 s ({err:.2f} m off): landing here")
                    break
                time.sleep(0.2)
            print(status_line(ap, self.mtf, start, yaw0))
            self.phase = "hover2"
            self._hold(3.0, (tn, te, hover_d, yaw0))

        self.phase = "land"
        print("landing")
        self.expected_mode = LAND
        ap.set_mode(LAND)
        t_end = time.monotonic() + 40.0
        while ap.snapshot()["armed"]:
            try:
                self.tick()
            except PilotTookOver:
                if not ap.snapshot()["armed"]:
                    break                        # disarmed between the check and tick(): landed
                raise
            if time.monotonic() > t_end:
                print("still armed 40 s after LAND: land manually")
                return
            time.sleep(0.2)
        print("landed and disarmed")
        print(status_line(ap, self.mtf, start, yaw0))

    def _hold(self, seconds, target):
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            if target:
                self.ap.goto_ned(*target)
            self.tick()
            time.sleep(0.2)

    def save(self, path):
        with open(path, "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["t_s", "phase", "mode", "armed", "north_m", "east_m", "down_m", "yaw_deg", "tof_m", "volt"])
            w.writerows(self.rows)
        print(f"log: {path}")


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--url", default="/dev/serial0,921600", help="Pixhawk link (TELEM2 on the Pi's UART0)")
    p.add_argument("--mtf01", default=None, help="MTF-01 port, e.g. /dev/ttyAMA3,115200 (required unless --no-mtf01)")
    p.add_argument("--no-mtf01", action="store_true", help="no MTF-01 (SITL, or a drone with another position source)")
    p.add_argument("--alt", type=float, default=1.0, help="take-off height above the floor, m (0.5-1.5)")
    p.add_argument("--dist", type=float, default=1.0, help="distance to move right, m (0-2; 0 = hover only)")
    p.add_argument("--min-volt", type=float, default=11.1, help="refuse to arm below this battery voltage")
    p.add_argument("--check", action="store_true", help="sensor check only: never arms")
    p.add_argument("--check-time", type=float, default=60.0)
    a = p.parse_args(argv)
    if not 0.5 <= a.alt <= 1.5 or not 0.0 <= a.dist <= 2.0:
        p.error("--alt must be 0.5-1.5 m and --dist 0-2 m")
    if not a.mtf01 and not a.no_mtf01:
        p.error("give --mtf01 PORT,BAUD (see README) or --no-mtf01")

    ap = Autopilot(a.url)
    mtf = Mtf01(a.mtf01, ap) if a.mtf01 else None
    try:
        if a.check:
            check(ap, mtf, a.check_time, a.min_volt)
            return 0
        print("checking sensors ...")
        t_end = time.monotonic() + 15.0
        while (prob := problems(ap, mtf, a.min_volt)) and time.monotonic() < t_end:
            time.sleep(0.5)
        print(status_line(ap, mtf))
        if prob:
            print("NOT ready, nothing armed:\n  - " + "\n  - ".join(prob))
            return 1
        print(f"\nPLAN: GUIDED, arm, take off to {a.alt:.2f} m, hover 3 s, move {a.dist:.2f} m RIGHT, "
              f"hover 3 s, land.\nPilot: throttle stick CENTRED, mode switch ready to flip to AltHold, "
              f"kill switch OFF (and ready).")
        if input("Area clear? Type GO and press Enter to fly: ").strip() != "GO":
            print("cancelled, nothing armed")
            return 1
        flight = Flight(ap, mtf, a)
        try:
            flight.run()
        except PilotTookOver as e:
            print(f"STOPPED: {e}. The script sends nothing more; the pilot has the drone.")
        except BaseException as e:               # Ctrl+C or an error: land if we are still the ones flying
            s = ap.snapshot()
            if s["armed"] and s["mode"] == GUIDED:
                print(f"\n{type(e).__name__}: {e} -> LAND")
                ap.command(M.MAV_CMD_DO_SET_MODE, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, LAND)
                time.sleep(1.0)
            if isinstance(e, (KeyboardInterrupt, RuntimeError, TimeoutError)):
                print(f"STOPPED: {type(e).__name__}: {e}")
                return 1
            raise
        finally:
            flight.save(time.strftime("flight_%Y%m%d_%H%M%S.csv"))
        return 0
    finally:
        ap.close()


if __name__ == "__main__":
    sys.exit(main())
