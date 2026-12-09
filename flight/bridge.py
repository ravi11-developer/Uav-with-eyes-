"""A3: MAVLink bridge between the Pi (or laptop in SITL) and ArduCopter.

- Reads ATTITUDE, LOCAL_POSITION_NED, HEARTBEAT (mode/armed) in a background thread.
- Sends DISTANCE_SENSOR (vision clearance, downward) at the control rate (>= 10 Hz).
- Sends GUIDED velocity setpoints (SET_POSITION_TARGET_LOCAL_NED, velocity only, yaw held).
- Takes off with MAV_CMD_NAV_TAKEOFF (ArduCopter GUIDED does not lift off from velocity setpoints).
- Sets the EKF origin (SET_GPS_GLOBAL_ORIGIN) at start-up: indoors there is no GPS, and without an
  origin ArduPilot publishes no local position and refuses GUIDED. A GPS origin (SITL) takes precedence.
- Sends the companion's horizontal position as VISION_POSITION_ESTIMATE (external navigation, VISO_TYPE 1):
  from the ArUco markers or from motion capture (send_vision_position).

Course frame: positions and velocities in the Vehicle interface are NED rotated by the heading
the drone had when it was armed, so x = along the course wherever the drone is pointed (the
fake course and the terrain map run along x). Place the drone on the start line facing the course.
- Implements the flight.mission.Vehicle interface.

Connection strings:
  SITL (laptop):      tcp:127.0.0.1:5760            (ArduPilot SITL serial0, sitl/ardupilot.sh)
  Pi -> Pixhawk:      /dev/serial0,921600           (TELEM2 = SERIAL2, SERIAL2_PROTOCOL=2)
  Pi -> Pixhawk USB:  /dev/ttyACM0,115200

DISTANCE_SENSOR carries whole centimetres (uint16), so ArduPilot sees 1 cm resolution.
The controller itself uses the full-precision clearance from the clearance source.
"""
from __future__ import annotations

import math
import os
import threading
import time

os.environ.setdefault("MAVLINK20", "1")   # MAVLink 2: extension fields (signal_quality, SIM_STATE lat_int)
from pymavlink import mavutil  # noqa: E402

from clearance_sources.base import ClearanceEstimate

# ArduCopter flight modes: HEARTBEAT.custom_mode is the plain mode number.
MODE_STABILIZE = 0
MODE_ALT_HOLD = 2
MODE_GUIDED = 4
MODE_LOITER = 5
MODE_LAND = 9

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
# Indoor EKF origin (any fixed point works; only local NED is used). Ignored once GPS set an origin.
ORIGIN_LAT_E7 = 174_457_000      # 17.4457 N
ORIGIN_LON_E7 = 783_486_000      # 78.3486 E
ORIGIN_ALT_MM = 500_000
TRUTH_PULL_PER_S = 0.5           # SIM_STATE fusion: pull toward the 1 cm-quantised position (1/s)
M_PER_DEG = 111_320.0


class MavlinkBridge:
    # Defaults for the external-navigation / truth attributes (also for bridges built without __init__ in tests).
    truth_for_control = False
    _origin_truth = None
    _yaw0_truth = 0.0
    _vision_yaw0 = None
    _truth_rp = (0.0, 0.0)
    statustexts = None

    def __init__(self, url: str = "tcp:127.0.0.1:5760", rate_hz: float = 20.0,
                 source_system: int = 245, heartbeat_timeout_s: float = 30.0,
                 ground_truth: bool = False, truth_for_control: bool = True):
        """ground_truth=True (SITL only): read the simulator's true pose (SIM_STATE) too.
        truth_for_control (with ground_truth): position_ned() returns the truth instead of the EKF. True for the
        fake clearance (it must be computed from the true height, like a camera would see it; the baro-based EKF
        height drifts by several cm). False when the position SOURCE is under test (ArUco / mocap external
        navigation): the mission then flies on the EKF estimate like the real drone, and only the simulated
        camera uses true_pose().
        SIM_STATE positions are quantised to 1 cm (ArduPilot's integer Location) but its NED velocities are
        exact, so the truth is the integrated velocity, pulled slowly toward the quantised position."""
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
            raise TimeoutError(f"no ArduPilot heartbeat on {url}")
        self.period = 1.0 / rate_hz
        self._lock = threading.Lock()
        self._att = (0.0, 0.0, 0.0)
        self._pos = (0.0, 0.0, 0.0)
        self._pos_t = 0.0
        self._armed = False
        self._custom_mode = 0
        self._landed_state = 0            # EXTENDED_SYS_STATE.landed_state (0 unknown, 1 on ground, 2 in air)
        # Flight-log substitutes (the Pixhawk's SD card can fail): motor PWM 1-4, vibration (m/s^2) + accel clipping
        # count, battery voltage. None until the first message.
        self._motors = None
        self._vibe = None
        self._batt_v = None
        self._origin = None              # local NED at arming: course origin, gear on the ground
        self._yaw0 = 0.0                 # heading at arming (EKF estimate): rotates velocity commands
        self._yaw0_pos = 0.0             # heading used to rotate positions (true heading in SITL)
        self._truth_yaw = None
        self._truth_rp = (0.0, 0.0)
        self.ground_truth = ground_truth
        self.truth_for_control = ground_truth and truth_for_control
        self._origin_truth = None        # truth (lat, lon, alt) at arming (ground_truth only)
        self._yaw0_truth = 0.0
        self._vision_yaw0 = None         # EKF heading when the first vision position was sent (course -> NED)
        self.statustexts: list[str] = []
        self._truth = None               # (lat_deg, lon_deg, alt_m) from the simulator (fused, see above)
        self._truth_t = None
        self._t_start = time.monotonic()
        self._next_tick = time.monotonic()
        self._running = True
        self._set_ekf_origin()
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
                raise TimeoutError("no SIM_STATE ground truth (SITL only)")

    # ---- background threads ----
    def _set_ekf_origin(self):
        self.m.mav.set_gps_global_origin_send(self.m.target_system, ORIGIN_LAT_E7, ORIGIN_LON_E7,
                                              ORIGIN_ALT_MM, int(time.time() * 1e6))

    def _request_streams(self):
        streams = [(mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, 50),
                   (mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 50),
                   (mavutil.mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 10),
                   (mavutil.mavlink.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 20),
                   (mavutil.mavlink.MAVLINK_MSG_ID_VIBRATION, 10),
                   (mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS, 2)]
        if self.ground_truth:
            streams.append((mavutil.mavlink.MAVLINK_MSG_ID_SIM_STATE, 50))
        for msg_id, hz in streams:
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                         mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                         msg_id, 1e6 / hz, 0, 0, 0, 0, 0)

    def _handle(self, msg):
        """Update state from one message (call with the lock held)."""
        typ = msg.get_type()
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
        elif typ == "EXTENDED_SYS_STATE":
            self._landed_state = msg.landed_state
        elif typ == "SERVO_OUTPUT_RAW" and msg.port == 0:
            self._motors = (msg.servo1_raw, msg.servo2_raw, msg.servo3_raw, msg.servo4_raw)
        elif typ == "VIBRATION":
            self._vibe = (msg.vibration_x, msg.vibration_y, msg.vibration_z,
                          msg.clipping_0 + msg.clipping_1 + msg.clipping_2)
        elif typ == "SYS_STATUS" and msg.voltage_battery != 65535:
            self._batt_v = msg.voltage_battery / 1000.0
        elif typ == "SIM_STATE":
            self._fuse_truth(msg, time.monotonic())
            self._truth_yaw = msg.yaw
            self._truth_rp = (msg.roll, msg.pitch)
        elif typ == "STATUSTEXT":
            print(f"[AP] {msg.text}")
            if self.statustexts is not None:
                self.statustexts.append(f"{time.monotonic() - self._t_start:7.2f}s {msg.text}")

    def _fuse_truth(self, msg, now: float):
        meas = (msg.lat_int * 1e-7, msg.lon_int * 1e-7, msg.alt)
        if self._truth is None or self._truth_t is None or now - self._truth_t > 0.5:
            self._truth, self._truth_t = meas, now
            return
        dt, self._truth_t = now - self._truth_t, now
        lat, lon, alt = self._truth
        k = min(1.0, TRUTH_PULL_PER_S * dt)
        lat += msg.vn * dt / M_PER_DEG
        lon += msg.ve * dt / (M_PER_DEG * math.cos(math.radians(lat)))
        alt -= msg.vd * dt
        self._truth = (lat + k * (meas[0] - lat), lon + k * (meas[1] - lon), alt + k * (meas[2] - alt))

    def _reader(self):
        while self._running:
            msg = self.m.recv_match(type=["ATTITUDE", "LOCAL_POSITION_NED", "HEARTBEAT", "STATUSTEXT",
                                          "SIM_STATE", "EXTENDED_SYS_STATE", "SERVO_OUTPUT_RAW", "VIBRATION",
                                          "SYS_STATUS"],
                                    blocking=True, timeout=0.5)
            if msg is None:
                continue
            with self._lock:
                self._handle(msg)

    def _heartbeat_tx(self):
        # ArduPilot's GCS failsafe watches this heartbeat (MAV_GCS_SYSID = 245, FS_GCS_ENABLE).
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

    def telemetry(self):
        """(motor PWM 1-4, (vibe x, y, z, clip count), battery V) for the flight log; each None if not received."""
        with self._lock:
            return self._motors, self._vibe, self._batt_v

    def _current(self):
        """Raw position used for control (call with the lock held): EKF local NED, or simulator truth
        (lat, lon, alt) when truth_for_control."""
        if self.truth_for_control:
            if self._truth is None:
                raise RuntimeError("no SIM_STATE ground truth (SITL only)")
            return self._truth
        return self._pos

    def _set_origin(self):
        """Call with the lock held."""
        self._origin = self._current()
        # With external navigation the course frame was fixed when the first vision position was sent: keep it,
        # so the EKF frame, the marker map and the course frame agree.
        self._yaw0 = self._vision_yaw0 if self._vision_yaw0 is not None else self._att[2]
        if self.ground_truth:
            self._origin_truth = self._truth
            self._yaw0_truth = self._truth_yaw if self._truth_yaw is not None else self._yaw0
        # SITL ground truth: positions are true, so rotate them with the TRUE heading. Using the EKF's
        # estimated yaw here tilts the course line by its few-degree yaw error (tens of cm over 6 m).
        self._yaw0_pos = self._yaw0_truth if self.truth_for_control else self._yaw0

    def position_age(self) -> float:
        """Seconds since the last LOCAL_POSITION_NED (the mission hovers if this grows)."""
        if self.truth_for_control:
            return 0.0
        return time.monotonic() - self._pos_t if self._pos_t else math.inf

    @staticmethod
    def _truth_ned(pos, origin):
        lat0 = math.radians(origin[0])                  # flat-earth lat/lon/alt -> NED metres
        return ((pos[0] - origin[0]) * M_PER_DEG, (pos[1] - origin[1]) * M_PER_DEG * math.cos(lat0),
                -(pos[2] - origin[2]))

    @staticmethod
    def _rotate(n, e, d, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        return (c * n + s * e, -s * n + c * e, d)

    def position_ned(self):
        """Course-frame position (x along the heading at arming, y right, z down) relative to
        where the drone was armed (course origin, gear on the ground)."""
        with self._lock:
            origin = self._origin
            pos = self._current() if origin is not None else None
        if origin is None:
            return (0.0, 0.0, 0.0)
        if self.truth_for_control:
            n, e, d = self._truth_ned(pos, origin)
        else:
            n, e, d = (p - o for p, o in zip(pos, origin))
        return self._rotate(n, e, d, self._yaw0_pos)

    def true_pose(self):
        """SITL truth in the course frame: (x, y, z, roll, pitch, yaw relative to the course). Before arming the
        origin is the current point (the drone sits on the start line)."""
        with self._lock:
            tr, yaw = self._truth, self._truth_yaw
            origin = self._origin_truth or tr
            yaw0 = self._yaw0_truth if self._origin_truth is not None else (yaw or 0.0)
            roll, pitch = self._truth_rp
        if tr is None:
            raise RuntimeError("no SIM_STATE ground truth (SITL only)")
        x, y, z = self._rotate(*self._truth_ned(tr, origin), yaw0)
        return (x, y, z, roll, pitch, (yaw or 0.0) - yaw0)

    def ekf_yaw(self) -> float:
        with self._lock:
            return self._att[2]

    def send_vision_position(self, x: float, y: float, z: float | None, yaw: float, t_capture: float,
                             roll: float = 0.0, pitch: float = 0.0, reset_counter: int = 0) -> None:
        """External navigation (VISO_TYPE 1). x, y: course frame (m, from the marker map / mocap origin); yaw:
        relative to the course. The course frame is turned into the EKF's NED with the EKF heading at the first
        call (the drone stands on the start line facing the course). z None: the EKF's own z (height comes from
        the baro, EK3_SRC1_POSZ 1). t_capture: time.monotonic() of the camera frame / mocap sample."""
        with self._lock:
            if self._vision_yaw0 is None:
                self._vision_yaw0 = self._att[2]
            yaw0 = self._vision_yaw0
            z_ekf = self._pos[2]
        c, s = math.cos(yaw0), math.sin(yaw0)
        n, e = c * x - s * y, s * x + c * y
        self.m.mav.vision_position_estimate_send(int(t_capture * 1e6), n, e, z_ekf if z is None else z,
                                                 roll, pitch, yaw0 + yaw, reset_counter=reset_counter)

    def mode(self) -> int:
        with self._lock:
            return self._custom_mode

    def in_land_mode(self) -> bool:
        return self.mode() == MODE_LAND

    def in_guided(self) -> bool:
        return self.mode() == MODE_GUIDED

    def armed(self) -> bool:
        with self._lock:
            return self._armed

    def landed(self) -> bool:
        """ArduCopter's land detector says the drone is on the ground. Once landed, GUIDED ignores velocity
        setpoints (found in SITL: a touch-down during a low oscillation left it armed on the floor)."""
        with self._lock:
            return self._landed_state == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND

    def _command(self, cmd, *params):
        p = list(params) + [0] * (7 - len(params))
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component, cmd, 0, *p)

    def _set_mode(self, mode: int):
        self._command(mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                      mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode)

    def start_guided(self, retries: int = 10) -> None:
        for _ in range(retries):
            self._set_mode(MODE_GUIDED)
            t_end = time.monotonic() + 1.0
            while time.monotonic() < t_end:
                if self.in_guided():
                    return
                time.sleep(0.05)
        raise RuntimeError("ArduPilot refused GUIDED (EKF origin / position estimate? see [AP] messages)")

    def arm(self, retries: int = 10) -> None:
        with self._lock:
            self._set_origin()
        for _ in range(retries):
            self._command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            t_end = time.monotonic() + 1.0
            while time.monotonic() < t_end:
                if self.armed():
                    return
                time.sleep(0.05)
        raise RuntimeError("arming refused (check the ArduPilot PreArm messages)")

    def takeoff(self, alt_m: float) -> None:
        """GUIDED take-off to alt_m above the arming point (ArduPilot holds position while climbing).
        Any later velocity setpoint ends the take-off and takes over."""
        self._command(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt_m)

    def send_velocity_ned(self, vx: float, vy: float, vz: float) -> None:
        """Velocity in the course frame (x along the course, z down); heading held at the arming yaw."""
        c, s = math.cos(self._yaw0), math.sin(self._yaw0)
        self.m.mav.set_position_target_local_ned_send(
            int((time.monotonic() - self._t_start) * 1000), self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED, VEL_ONLY_MASK,
            0, 0, 0, c * vx - s * vy, s * vx + c * vy, vz, 0, 0, 0, self._yaw0, 0)

    def send_distance_sensor(self, est: ClearanceEstimate) -> None:
        """Vision clearance as a downward range sensor (RNGFND1_TYPE=10). Invalid estimates are not
        sent, so ArduPilot's rangefinder timeout marks the sensor as unhealthy."""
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
        self._set_mode(MODE_LAND)

    def step(self) -> None:
        """Sleep until the next control tick (fixed rate, no drift)."""
        self._next_tick += self.period
        dt = self._next_tick - time.monotonic()
        if dt > 0:
            time.sleep(dt)
        else:
            self._next_tick = time.monotonic()
