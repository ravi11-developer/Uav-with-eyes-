"""A3: MAVLink bridge between the Pi (or laptop in SITL) and PX4.

- Reads ATTITUDE, LOCAL_POSITION_NED, HEARTBEAT (mode/armed) in a background thread.
- Sends DISTANCE_SENSOR (vision clearance, downward) at the control rate (>= 10 Hz).
- Sends offboard velocity setpoints (SET_POSITION_TARGET_LOCAL_NED, velocity only, yaw held).

Course frame: positions and velocities in the Vehicle interface are NED rotated by the heading
the drone had when it was armed, so x = along the course wherever the drone is pointed (the
fake course and the terrain map run along x). Place the drone on the start line facing the course.
- Implements the flight.mission.Vehicle interface.

Connection strings:
  SITL (laptop):      udpin:0.0.0.0:14540          (PX4 offboard API port)
  Pi -> Pixhawk:      /dev/serial0,921600           (TELEM2, MAV_1_CONFIG=TELEM 2)
  Pi -> Pixhawk USB:  /dev/ttyACM0,115200

DISTANCE_SENSOR carries whole centimetres (uint16), so PX4 sees 1 cm resolution.
The controller itself uses the full-precision clearance from the clearance source.
"""
from __future__ import annotations

import math
import os
import threading
import time

os.environ.setdefault("MAVLINK20", "1")   # PX4 speaks MAVLink 2; extension fields (signal_quality) need it
from pymavlink import mavutil  # noqa: E402

from clearance_sources.base import ClearanceEstimate

PX4_MAIN_MODE_OFFBOARD = 6
PX4_MAIN_MODE_AUTO = 4
PX4_SUB_MODE_AUTO_LAND = 6
VEL_ONLY_MASK = (
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_Y_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_Z_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
)
RANGE_MIN_CM = 1
RANGE_MAX_CM = 100


def px4_main_mode(custom_mode: int) -> int:
    return (custom_mode >> 16) & 0xFF


class MavlinkBridge:
    def __init__(self, url: str = "udpin:0.0.0.0:14540", rate_hz: float = 20.0,
                 source_system: int = 245, heartbeat_timeout_s: float = 30.0,
                 ground_truth: bool = False):
        """ground_truth=True (SITL only): position_ned() comes from the simulator's true pose
        (HIL_STATE_QUATERNION) instead of the EKF. The fake clearance must be computed from the
        true height, like a camera would see it; the baro-based EKF height drifts by +-15 cm."""
        self.m = mavutil.mavlink_connection(url, source_system=source_system)
        # The heartbeat thread and the control loop both send: serialise every packet
        # (all pymavlink *_send calls go through mav.send).
        self._tx = threading.Lock()
        _send = self.m.mav.send

        def locked_send(*args, **kwargs):
            with self._tx:
                return _send(*args, **kwargs)
        self.m.mav.send = locked_send
        hb = self.m.wait_heartbeat(timeout=heartbeat_timeout_s)
        if hb is None:
            raise TimeoutError(f"no PX4 heartbeat on {url}")
        self.period = 1.0 / rate_hz
        self._lock = threading.Lock()
        self._att = (0.0, 0.0, 0.0)
        self._pos = (0.0, 0.0, 0.0)
        self._pos_t = 0.0
        self._armed = False
        self._custom_mode = 0
        self._origin = None              # local NED at arming: course origin, gear on the ground
        self._yaw0 = 0.0                 # heading at arming (PX4 estimate): rotates velocity commands
        self._yaw0_pos = 0.0             # heading used to rotate positions (true heading in SITL)
        self._truth_yaw = None
        self.ground_truth = ground_truth
        self._truth = None               # (lat_deg, lon_deg, alt_m) from the simulator
        self._t_start = time.monotonic()
        self._next_tick = time.monotonic()
        self._running = True
        self._request_streams()
        self._rx = threading.Thread(target=self._reader, daemon=True)
        self._rx.start()
        self._hb = threading.Thread(target=self._heartbeat_tx, daemon=True)
        self._hb.start()
        if ground_truth:
            t_end = time.monotonic() + 5.0
            while self._truth is None and time.monotonic() < t_end:
                time.sleep(0.05)
            if self._truth is None:
                raise TimeoutError("no HIL_STATE_QUATERNION ground truth (SITL only)")

    # ---- background threads ----
    def _request_streams(self):
        streams = [(mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, 50),
                   (mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 50)]
        if self.ground_truth:
            streams.append((mavutil.mavlink.MAVLINK_MSG_ID_HIL_STATE_QUATERNION, 50))
        for msg_id, hz in streams:
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                         mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                         msg_id, 1e6 / hz, 0, 0, 0, 0, 0)

    def _reader(self):
        while self._running:
            msg = self.m.recv_match(type=["ATTITUDE", "LOCAL_POSITION_NED", "HEARTBEAT", "STATUSTEXT",
                                          "HIL_STATE_QUATERNION"],
                                    blocking=True, timeout=0.5)
            if msg is None:
                continue
            typ = msg.get_type()
            with self._lock:
                if typ == "ATTITUDE":
                    self._att = (msg.roll, msg.pitch, msg.yaw)
                elif typ == "LOCAL_POSITION_NED":
                    self._pos = (msg.x, msg.y, msg.z)
                    self._pos_t = time.monotonic()
                elif typ == "HEARTBEAT" and msg.get_srcSystem() == self.m.target_system \
                        and msg.get_srcComponent() == mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1 \
                        and msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                    # Only the autopilot's own heartbeat carries armed/mode (pymavlink leaves
                    # target_component at 0 = broadcast, so it can't be used as the filter).
                    armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    if armed and not self._armed and self._origin is None:
                        self._set_origin()               # armed by the pilot (RC)
                    if not armed and self._armed:
                        self._origin = None
                    self._armed = armed
                    self._custom_mode = msg.custom_mode
                elif typ == "HIL_STATE_QUATERNION":
                    self._truth = (msg.lat * 1e-7, msg.lon * 1e-7, msg.alt * 1e-3)
                    w, x, y, z = msg.attitude_quaternion
                    self._truth_yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
                elif typ == "STATUSTEXT":
                    print(f"[PX4] {msg.text}")

    def _heartbeat_tx(self):
        while self._running:
            self.m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                                      mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            time.sleep(1.0)

    def close(self):
        self._running = False
        self._rx.join(timeout=1.0)
        self._hb.join(timeout=1.5)
        self.m.close()

    # ---- Vehicle interface ----
    def time(self) -> float:
        return time.monotonic()

    def attitude_rpy(self):
        with self._lock:
            return self._att

    def _current(self):
        """Raw position (call with the lock held): EKF local NED, or simulator truth (lat, lon, alt)."""
        if self.ground_truth:
            if self._truth is None:
                raise RuntimeError("no HIL_STATE_QUATERNION ground truth (SITL only)")
            return self._truth
        return self._pos

    def _set_origin(self):
        """Call with the lock held."""
        self._origin = self._current()
        self._yaw0 = self._att[2]
        # SITL ground truth: positions are true, so rotate them with the TRUE heading. Using PX4's
        # estimated yaw here tilted the course line by its few-degree yaw error (33 cm over 6 m).
        self._yaw0_pos = self._truth_yaw if (self.ground_truth and self._truth_yaw is not None) else self._yaw0

    def position_age(self) -> float:
        """Seconds since the last LOCAL_POSITION_NED (the mission hovers if this grows)."""
        if self.ground_truth:
            return 0.0
        return time.monotonic() - self._pos_t if self._pos_t else math.inf

    def position_ned(self):
        """Course-frame position (x along the heading at arming, y right, z down) relative to
        where the drone was armed (course origin, gear on the ground)."""
        with self._lock:
            origin = self._origin
            pos = self._current() if origin is not None else None
        if origin is None:
            return (0.0, 0.0, 0.0)
        if self.ground_truth:                       # flat-earth lat/lon/alt -> NED metres
            lat0 = math.radians(origin[0])
            n, e, d = ((pos[0] - origin[0]) * 111_320.0,
                       (pos[1] - origin[1]) * 111_320.0 * math.cos(lat0),
                       -(pos[2] - origin[2]))
        else:
            n, e, d = (p - o for p, o in zip(pos, origin))
        c, s = math.cos(self._yaw0_pos), math.sin(self._yaw0_pos)
        return (c * n + s * e, -s * n + c * e, d)

    def in_land_mode(self) -> bool:
        with self._lock:
            cm = self._custom_mode
        return px4_main_mode(cm) == PX4_MAIN_MODE_AUTO and (cm >> 24) & 0xFF == PX4_SUB_MODE_AUTO_LAND

    def armed(self) -> bool:
        with self._lock:
            return self._armed

    def in_offboard(self) -> bool:
        with self._lock:
            return px4_main_mode(self._custom_mode) == PX4_MAIN_MODE_OFFBOARD

    def arm(self, retries: int = 10) -> None:
        with self._lock:
            self._set_origin()
        for _ in range(retries):
            # Stream setpoints first: PX4 refuses to arm in OFFBOARD without them
            # (e.g. after a companion crash left the vehicle in OFFBOARD).
            for _ in range(10):
                self.send_velocity_ned(0, 0, 0)
                time.sleep(0.05)
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                         mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                                         1, 0, 0, 0, 0, 0, 0)
            t_end = time.monotonic() + 1.0
            while time.monotonic() < t_end:
                self.send_velocity_ned(0, 0, 0)
                if self.armed():
                    return
                time.sleep(0.05)
        raise RuntimeError("arming refused (check PX4 preflight messages)")

    def start_offboard(self, retries: int = 10) -> None:
        # PX4 needs a setpoint stream (> 2 Hz) before it accepts OFFBOARD.
        for _ in range(10):
            self.send_velocity_ned(0, 0, 0)
            time.sleep(0.05)
        for _ in range(retries):
            for _ in range(5):
                self.send_velocity_ned(0, 0, 0)
                time.sleep(0.05)
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                         mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
                                         mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                                         PX4_MAIN_MODE_OFFBOARD, 0, 0, 0, 0, 0)
            t_end = time.monotonic() + 1.0
            while time.monotonic() < t_end:
                self.send_velocity_ned(0, 0, 0)
                if self.in_offboard():
                    return
                time.sleep(0.05)
        raise RuntimeError("PX4 refused OFFBOARD")

    def send_velocity_ned(self, vx: float, vy: float, vz: float) -> None:
        """Velocity in the course frame (x along the course, z down); heading held at the arming yaw."""
        c, s = math.cos(self._yaw0), math.sin(self._yaw0)
        self.m.mav.set_position_target_local_ned_send(
            int((time.monotonic() - self._t_start) * 1000), self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED, VEL_ONLY_MASK,
            0, 0, 0, c * vx - s * vy, s * vx + c * vy, vz, 0, 0, 0, self._yaw0, 0)

    def send_distance_sensor(self, est: ClearanceEstimate) -> None:
        """Vision clearance as a downward range sensor. Invalid estimates are not sent,
        so PX4's range timeout marks the sensor as lost."""
        if not est.valid or not math.isfinite(est.clearance_m):
            return
        cm = int(round(min(max(est.clearance_m * 100, RANGE_MIN_CM), RANGE_MAX_CM)))
        quality = max(1, min(100, est.n_points // 50))
        self.m.mav.distance_sensor_send(
            int((time.monotonic() - self._t_start) * 1000), RANGE_MIN_CM, RANGE_MAX_CM, cm,
            mavutil.mavlink.MAV_DISTANCE_SENSOR_UNKNOWN, 0,
            mavutil.mavlink.MAV_SENSOR_ROTATION_PITCH_270, 1, signal_quality=quality)

    def land(self) -> None:
        # Called every tick by the mission; resend at most once per second.
        now = time.monotonic()
        if now - getattr(self, "_last_land", 0.0) < 1.0:
            return
        self._last_land = now
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                     mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0)

    def step(self) -> None:
        """Sleep until the next control tick (fixed rate, no drift)."""
        self._next_tick += self.period
        dt = self._next_tick - time.monotonic()
        if dt > 0:
            time.sleep(dt)
        else:
            self._next_tick = time.monotonic()
