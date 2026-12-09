<div class="titlepage">
<div class="ttl">Project Viva Preparation</div>
<div class="sub">Pushpak Vimaan: Vision-Based Terrain Clearance Control</div>
<div class="sub2">EC4.402 Introduction to UAV Design · Project 3 (Track A, fully autonomous)</div>
<div class="meta">
Repository branch <code>line-demo</code> (HEAD <code>f5bd2d1</code> + uncommitted changes of 5 Dec 2026)<br>
Prepared 5 December 2026 from the code, configuration, parameter files, documentation and flight logs
</div>
<div class="howto">
<b>How to use this document.</b> Section 4 holds the 71 approved viva questions. Each answer starts with a
<b>short answer</b> (say it first), followed by an explanation sized for about 2 minutes of speaking, a formula
or example where it helps, and one likely cross-question. Sections 1–3 give the background you need to answer
follow-ups; Section 5 is the last-hour revision sheet.<br><br>
<span class="verify">⚠ Verify</span> marks a fact the repository does not settle; check it before the viva.
</div>
</div>

<div class="toc-page" markdown="1">
<div class="toctitle">Contents</div>

[TOC]

</div>

<h1 class="nonum">Abbreviations</h1>

| Term | Meaning |
|---|---|
| AHRS | Attitude and Heading Reference System |
| ArUco | Square fiducial (marker) system from the University of Córdoba, built into OpenCV |
| BEC / UBEC | (Universal) Battery Eliminator Circuit: a 5 V regulator |
| CG | Centre of gravity |
| ChArUco | Chessboard with ArUco markers in the white squares (used for calibration) |
| CSI | Camera Serial Interface (the Pi's ribbon-cable camera port) |
| DoF | Degrees of freedom (6-DoF pose = 3 position + 3 rotation) |
| EKF / EKF3 | Extended Kalman Filter / ArduPilot's third-generation EKF |
| ESC | Electronic Speed Controller |
| ExtNav | External Navigation: a position/attitude estimate sent in from outside the autopilot |
| FC | Flight controller (here the Pixhawk) |
| FLU / FRD | Body axes Forward-Left-Up / Forward-Right-Down |
| FOV / HFOV | Field of view / horizontal field of view |
| GCS | Ground Control Station (here the Pi acts as one, system ID 245) |
| GUIDED | ArduCopter mode in which a companion computer sends position/velocity targets |
| IMU | Inertial Measurement Unit (gyroscope + accelerometer) |
| IPPE | Infinitesimal Plane-based Pose Estimation (planar PnP solver) |
| MAVLink | Micro Air Vehicle Link: the message protocol between the Pi and the Pixhawk |
| NED | North-East-Down local frame (ArduPilot's world frame) |
| PID | Proportional-Integral-Derivative controller |
| PnP | Perspective-n-Point: camera pose from known 3-D points and their image positions |
| PSC / ATC | ArduCopter Position Controller / Attitude Controller parameter groups |
| PWM | Pulse-width modulation (motor command, 1000–2000 µs) |
| RANSAC | Random Sample Consensus (robust model fitting) |
| RC | Radio control (FlySky FS-i6X transmitter) |
| RMS / RMSE | Root mean square (error) |
| SGBM | Semi-Global Block Matching (stereo depth algorithm) |
| SITL | Software-In-The-Loop: the real ArduCopter code running against a simulated vehicle |
| ToF | Time of Flight (range sensor) |
| VIO | Visual-Inertial Odometry |
| VISO | ArduPilot's visual odometry / external-navigation parameter group |

# 1. Project Statement and Overview

## 1.1 Original problem statement

From `problem-statement/course_project_problems_description.pdf`, Project 3, **Vision-Based Terrain Clearance
Control**, control mode **fully autonomous**:

> Design and build a UAV that flies autonomously over a terrain course and keeps a roughly constant clearance above
> the local terrain. The course is built from cardboard structures of different heights, widths, orientations, and
> slopes. The UAV must estimate the terrain with vision and keep adjusting its altitude as the terrain rises and
> falls. The goal is constant terrain-relative clearance, not constant global altitude.

**Sensing constraint:** vision must be the primary method for estimating terrain-relative clearance. A
downward-facing ToF, LiDAR or ultrasonic sensor may not be the primary terrain-distance measurement. Other sensors
may be used for general state estimation.

**Deliverables:** a vision system that observes the terrain; vision-based terrain detection and estimation;
estimation of terrain-relative clearance; a state-estimation system; a terrain-clearance controller; autonomous
navigation over the course; measured clearance-tracking error.

**Expected demonstration:** take off and reach the clearance → fly autonomously → detect the terrain with vision →
hold the clearance → fly over structures of different heights → adjust altitude as the terrain changes → fly over
sloped or differently oriented sections → finish and land safely.

## 1.2 The problem explained

A normal drone holds a *global* altitude: its barometer or GPS keeps it at a fixed height above the take-off point.
Over a box 28 cm tall, a drone holding 35 cm above the floor would have only 7 cm left. Terrain clearance means the
**height above whatever is directly below** must stay constant, so the drone must (1) know what is under it and
ahead of it, (2) know its own height precisely (centimetre level), and (3) climb *before* a box arrives under its
frame, because a drone cannot change height instantly.

Indoors, two more problems appear. There is no GPS, so the autopilot does not know its horizontal position and
ArduCopter refuses autonomous modes ("Need Position Estimate"). And the barometer is useless at this scale: our
logs showed it swinging ±0.5 m and drifting up to +2.4 m in prop wash (`docs/session_report_2026-12-01.md`).

## 1.3 Why the problem matters

Terrain-following is what crop-spraying drones, inspection drones (pipelines, power lines), search-and-rescue
drones over rubble and planetary helicopters do. All of them must hold a constant height over uneven ground.
Doing it with vision instead of a LiDAR is cheaper and lighter, and a camera also gives position and heading.

## 1.4 Objectives

1. Take off, reach and hold **15 cm** clearance (the demonstration target; 20 → 15 → 10 cm was the planned order).
2. Estimate position, height and heading **with one camera only**: no GPS, no motion capture, no optical flow, no
   rangefinder in the loop.
3. Fly autonomously along a straight course of boxes of different heights (and ramps) and land safely.
4. Stay safe: land automatically on any loss of vision or inconsistency; keep the pilot able to take over.
5. Measure the clearance-tracking error.

## 1.5 Proposed solution in one paragraph

Printed **ArUco markers** (76 mm black square, one about every 10 cm) are glued on the floor, every box top and the
ramps. An **Arducam OV9281** global-shutter camera on a **Raspberry Pi 4** looks forward and down along the course.
For every visible marker, OpenCV finds its corners and **`solvePnP` (IPPE)** recovers the camera's full pose relative
to that marker, using the marker's **known size** as the scale. Each marker's surveyed position on the course turns
that into the drone's position, height and heading; the median of all markers that agree is sent to the
**Pixhawk (ArduCopter 4.7.3)** as `VISION_POSITION_ESTIMATE`, where **EKF3** fuses it with the IMU. The Pi computes a
**height profile** z(x) = (highest surface under the drone's footprint) + 15 cm, slope-limited so the climb starts
early, and streams **GUIDED position + velocity setpoints** along a minimum-jerk path. ArduCopter's cascaded
controllers fly the drone. Layers of safety checks land the drone if anything looks wrong.

## 1.6 Overall system architecture

![System architecture of the flown pipeline (line/line_nav.py)](viva_figures/f1_architecture.png)

## 1.7 Complete working pipeline

1. **Set-up.** The drone sits on the 20 cm start stand, facing along the course (camera end first). The pilot holds
   the RC; the operator starts `line_nav.py` on the Pi.
2. **Pre-flight checks** (`preflight()`): ≥ 12 poses/s, ≥ 2 markers agreeing, measured height on the stand within
   3 cm of the map, ≤ 8 cm off the line, camera heading = mount yaw (±10°), EKF = markers (3 cm, 5°), IMU tilt =
   camera tilt (±4°). All must hold for 2 s.
3. The plan is printed; the operator types `go`; the **pilot flips SwC to GUIDED** (the start signal).
4. **Arm and take off** with `MAV_CMD_NAV_TAKEOFF` to the profile height over the start; no setpoints are sent until
   the height has settled (1 s mean within 3 cm, no frame 7 cm off).
5. **Every camera frame (~30 fps):** capture → detect markers → per-marker pose → drone pose (median, 5 cm outlier
   cut) → lone-jump filter → `VISION_POSITION_ESTIMATE` to the Pixhawk with the capture time.
6. **EKF3** (IMU prediction at 400 Hz) fuses the delayed marker pose (60 ms) for X, Y, Z and yaw.
7. **Every 50 ms (20 Hz):** the flight loop evaluates the current leg (hold start → line → hold end), takes x from the
   minimum-jerk curve and z from the height profile, and sends `SET_POSITION_TARGET_LOCAL_NED` (position + velocity).
8. **ArduCopter** closes the loops: position → velocity → acceleration → lean angle/thrust → body rates → motors.
9. **Safety:** each tick `danger()` checks pose age, EKF-vs-marker agreement, off-line, off-setpoint, too high,
   too low and end-of-markers; any trip → LAND. Autopilot failsafes cover Pi loss, RC loss and EKF loss.
10. **Path done → LAND → disarm**; the CSV log and event file are saved.

## 1.8 Hardware and software requirements

| Hardware | Model / value | Role |
|---|---|---|
| Frame | 450-class quad X | Airframe |
| Motors / props | 4 × 2212 1000 KV, 10×4.5 props | Thrust |
| ESCs | 4 × 30 A | Motor drive (PWM from Pixhawk MAIN OUT 1–4) |
| Battery | 3S LiPo 3300 mAh (12.6 V full) | Power; power module measures V/I |
| Flight controller | Radiolink Pixhawk V3.0 (fmuv3, Pixhawk 2.4.8 layout), **ArduCopter 4.7.3** | IMU, EKF, control, failsafes |
| Companion computer | Raspberry Pi 4 Model B, powered by a 5 V UBEC | Vision, pose, path, safety logic |
| Camera | Arducam B0224 **OV9281**: 1 MP (1280×800), global shutter, mono, M12 110° (H) lens; CSI | The only sensor for position/height/heading |
| RC | FlySky FS-i6X + FS-iA6B (PPM) | SwA = motor emergency stop, SwC = Stabilize / Loiter / Guided |
| Markers | ArUco DICT_4X4_50, ids 0–49, 76 mm squares (printed at 95 %), matte paper | Passive landmarks |
| Pi ↔ Pixhawk | USB serial (`/dev/ttyACM0`), MAVLink 2 | Commands and telemetry <span class="verify">⚠ Verify: USB is the code default and the 12:22 command did not override it; the wiring doc also describes a TELEM2 UART</span> |

| Software | Use |
|---|---|
| Python 3, NumPy, PyYAML | All Pi code |
| OpenCV (`cv2.aruco`, `solvePnPGeneric`, calibration) | Detection, pose, ChArUco calibration |
| Picamera2 / libcamera | Camera capture with fixed exposure and in-sensor 180° flip |
| pymavlink | MAVLink messages (`flight/bridge.py`) |
| ArduCopter 4.7.3 | Flight control, EKF3, failsafes |
| ArduCopter SITL in Docker | Closed-loop simulation with a simulated marker camera |
| pytest | Unit and closed-loop tests |



# 2. Complete Technical Working

This section follows the data from the hardware through the camera, the pose, the estimator and the planner to the
motors. Each component lists **what** it is, **why** we use it, **how** it works, **how we implemented** it,
**interactions**, **limitations** and **alternatives**. The detailed reasoning is in the Section 4 answers, which
are cross-referenced (e.g. "→ A7").

<div class="note"><b>Two pipelines exist in the repository.</b> The one <b>flown on the real drone</b> is
<code>line/line_nav.py</code> (sections 2.1–2.14). The older <code>flight/</code> pipeline (section 2.15) measures the
terrain heights with the camera and has its own PID controller; it was verified in ArduCopter SITL only
(<code>docs/SPECIFICATION.md</code> §7: "not yet set up on the Pi").</div>

## 2.1 Airframe and propulsion

- **What:** 450-class quad X; motors 1 (front-right, CCW), 2 (rear-left, CCW), 3 (front-left, CW), 4 (rear-right, CW);
  10×4.5 props; 30 A ESCs; 3S 3300 mAh LiPo through the Pixhawk power module.
- **Why:** standard, cheap, enough thrust margin for a Pi + camera (hover throttle learned at about 0.33–0.35).
- **How:** diagonal motors spin the same way so the reaction torques cancel; yaw is made by speeding up one diagonal
  pair and slowing the other.
- **Limitations found in logs:** the CCW pair ran about +170–200 µs above the CW pair (yaw-torque imbalance, yaw output
  ≈ +0.2), the CG was forward, and M1 hit the 1950 µs limit in one flight (`docs/session_report_2026-12-01.md`, flight
  logs of 4–5 Dec). Battery sag (11.7 → 10.3 V, down to 9.8 V on a worn pack) weakened thrust over a flight;
  voltage compensation (`MOT_BAT_VOLT_MAX 12.6`, `MOT_BAT_VOLT_MIN 9.9`) was turned on for the best run.
- **Legs removed (4 Dec):** with the legs on, the camera was too high and markers on the low start platform too
  oblique; the drone now starts on a 20 cm stand and the lens is 5 cm above the drone's lowest point.

## 2.2 Flight controller and firmware

- **What:** Radiolink Pixhawk V3.0 (fmuv3) with **ArduCopter 4.7.3**.
- **Why ArduCopter, not PX4:** this class of board often exposes only 1 MB of flash; PX4 v1.14 does not fit, while
  ArduPilot ships a 1 MB build (`docs/technical_report_draft.md` §2). ArduPilot also has a documented non-GPS
  "external navigation" path for vision positions.
- **How:** runs the IMU sampling, EKF3, the position/attitude controllers at 400 Hz (`SCHED_LOOP_RATE 400`), the motor
  mixer and the failsafes. In GUIDED mode it follows targets from the Pi.
- **Key settings:** see the EKF table in 2.10 and the controller table in 2.13. Only one IMU is active
  (`EK3_IMU_MASK 3` reads back as 1 after a reboot: this board has one usable IMU).

## 2.3 Companion computer and communication

- **What:** Raspberry Pi 4 running Python; connected to the Pixhawk by **USB serial, MAVLink 2** (the
  `line_nav.py` default `/dev/ttyACM0`). <span class="verify">⚠ Verify the cable you flew with.</span>
- **Why a Pi 4:** the team's available computer; ArUco on a 960×600 grey image takes about 13 ms per frame on it,
  so 30 fps is possible; stereo matching was too heavy for it.
- **How the link works:** `flight/bridge.py` opens the port with pymavlink, starts a reader thread that keeps the latest
  `ATTITUDE`, `LOCAL_POSITION_NED`, `HEARTBEAT` (armed, mode), `SERVO_OUTPUT_RAW`, `VIBRATION` and `SYS_STATUS`, and a
  heartbeat thread that sends a 1 Hz heartbeat as **system ID 245** (the GCS failsafe watches it). Message rates are
  requested with `MAV_CMD_SET_MESSAGE_INTERVAL` (attitude and local position at 50 Hz).
- **Messages sent:** `SET_GPS_GLOBAL_ORIGIN` (once), `VISION_POSITION_ESTIMATE` (every pose), `SET_POSITION_TARGET_LOCAL_NED`
  (20 Hz), `COMMAND_LONG` for arm (`MAV_CMD_COMPONENT_ARM_DISARM`), take-off (`MAV_CMD_NAV_TAKEOFF`) and mode changes
  (`MAV_CMD_DO_SET_MODE` → LAND). → I15

## 2.4 Camera and mount

- **What:** OV9281, 1280×800, **global shutter**, monochrome, NoIR, M12 lens 110° horizontal; processed at
  **960×600** (`working_width 960`).
- **Mount (measured 4 Dec):** **41.6° below horizontal**, **portrait** (long image side along the course), **mount yaw
  180°** (looks out of the Pixhawk's tail, so the drone flies tail-first), mount roll 3.9°, lens 5 cm above the drone's
  lowest point and 9 cm ahead of the centre (`config/drone.yaml`, `mono_camera`).
- **Why:** global shutter = no rolling-shutter skew while moving; mono = more light per pixel, markers are black/white
  anyway; 45° portrait = 7–11 markers in view and the next box seen ≥ 37 cm early (straight down sees the box only
  when already over it) (`docs/aruco_design.md` §4). → H7
- **How implemented:** `camera/mono.py` uses Picamera2 with **auto-exposure off**, fixed exposure (1500 µs daylight,
  3000 µs evening) and fixed gain (1–3), and flips the image 180° in the sensor (`rotate_180`), because the board is
  mounted upside down. The geometry (tilt, portrait, roll, yaw, offset) lives in `perception/geometry.py`. → I19
- **Limitations:** the bracket was loose: the measured tilt moved by about 6° per flight on 4 Dec (re-estimated
  between 29° and 62° during the day); exposure must be matched to the room light by hand.

![Side view of the camera geometry at 15 cm clearance (drawn to scale; field of view approximate)](viva_figures/f2_camera_geometry.png)

## 2.5 Markers, course and marker map

- **Markers:** ArUco **DICT_4X4_50** (16 data bits, 50 IDs, the biggest cells for a given print size → detectable
  when small or blurred), black square **76 mm** (printed at 95 %), tile with white border 93 mm, one about every 10 cm
  on the centre line, arrows pointing along the course, matte paper glued flat, never on vertical faces.
- **Course (terrain map `line/markers_terrain.yaml`, values used at the 12:22 run on 4 Dec):**

| Section | x range (m) | Surface height | Markers |
|---|---|---|---|
| Start stand | −0.30 … 0.064 | 20 cm | (drone starts at x ≈ −0.08) |
| Long box | 0.064 … 0.790 | 6 cm | 0–6 |
| Orange box | 0.796 … 0.999 | 12 cm | 7–8 |
| Middle box | 1.006 … 1.353 | 27 cm (re-measured 28.5 cm on 5 Dec) | 9–11 |
| Tall box | 1.356 … 1.605 | 35 cm (re-measured 28.5 cm on 5 Dec) | 12–13 |
| Floor (green strip) | 1.67 … 2.96 | 0 | 14–27 |
| Floor, ramp up 30.7°, black box 27 cm, ramp down 28.3°, floor | 3.08 … 5.28 | 0 → 27 → 0 | 28–49 (added 4 Dec ~16:50) |

- **Marker positions** were measured from top-view phone photos by bundle adjustment (the 76 mm squares give the
  scale; reprojection RMS 0.6–1.1 px; about ±1 cm in x, ±2–3 cm in y), and each marker's **z** is the height of the
  surface it lies on. <span class="verify">⚠ Verify which box heights you will quote: the map now holds 28.5 cm for
  the middle and tall boxes (uncommitted, 5 Dec); the best run used 27 / 35 cm.</span>
- **Limitation:** a surface without markers is invisible; markers must stay flat in prop wash.

## 2.6 Camera calibration

- **What:** estimates the intrinsic matrix K (fx, fy, cx, cy) and the 5 distortion coefficients (k1, k2, p1, p2, k3)
  of the Brown–Conrady model, so pixel positions can be turned into accurate rays.
- **How implemented:** `perception/calibration.py` with a **ChArUco** board (5×7 squares of 35 mm, DICT_5X5_100, a
  different dictionary so it is never confused with course markers). Current file `config/mono_calib.yaml`:
  fx = 681.8, fy = 642.8, cx = 625.8, cy = 440.5 px at 1280×800 (scaled by 0.75 to 960 px: **f ≈ 511 px**),
  k1 = −0.399 (strong barrel distortion), **RMS 1.05 px from 27 views**.
- **Limitation:** marked **interim**: one board orientation, only the image centre covered; target was < 0.5 px. A
  2 % focal-length error gives about a 2 % distance error (≈ 6 mm at 30 cm). → A12

## 2.7 Marker detection and per-marker pose

- **What:** `perception/aruco.py`. `cv2.aruco.ArucoDetector` (with a fallback for OpenCV < 4.7) and **sub-pixel corner
  refinement**, then `cv2.solvePnPGeneric(..., SOLVEPNP_IPPE_SQUARE)` per marker.
- **How:** the four corners of a square of known side S define a homography; IPPE solves the pose of a planar square
  in closed form and returns **two** candidate poses (the planar ambiguity). We keep the one whose normal points most
  **upward in the level frame** (camera mount rotation × IMU roll/pitch), and reject the marker if that "upness" is
  < 0.3, if its shortest side is < 15 px, or if it is seen more obliquely than 75°. → A4, A5, A7
- **Output:** for each marker, R (marker → camera rotation) and t (marker centre in camera coordinates).

## 2.8 Drone pose from the markers

`line/marker_pose.py`, `PoseSolver`:

```eq
R_course_cam  = R_cm · Rᵀ
p_cam         = p_marker + R_cm · (−Rᵀ t)
R_course_body = R_course_cam · R_body_camᵀ
p_gear        = p_cam − R_course_body · o_body
```

R_cm = marker axes in the course frame (flat or ramp); p_cam = camera centre in the course frame; R_body_cam = mount
geometry; o_body = lens offset from the gear-bottom point.

Every visible marker gives one answer. The **median** position is taken; markers more than **5 cm** from it are
dropped; the remaining rotations are averaged and projected back onto a valid rotation by **SVD**. The result is a
`Pose(p, R, n_agreeing, n_seen, ids)`. The reference point is the **bottom of the landing gear** below the centre, so
its z minus the surface height is the clearance. → A9, A10, M7

## 2.9 Measurement filtering

- **Lone-jump filter** (`line/marker_feed.py`): a pose that rests on **one** marker and is more than **12 cm** from
  the last accepted pose of less than **0.5 s** ago is dropped. Reason: on 4 Dec at 12:35 one misread frame put the
  drone at x 162 / y −36 cm while it was at x 107 / y −4, and the EKF jump that followed landed it. After 0.5 s with
  no accepted pose the next one is taken whatever it says, so a bad reference cannot lock poses out. → R3
- **Camera thread:** runs at up to 30 fps in its own thread (`MarkerFeed`); exceptions are caught and reported by the
  pre-flight check; poses are timestamped with the **capture** time. In the 12:22 flight the pose age when used was
  **38 ms median, 54 ms p95**, with a median of **5 markers** per pose (6 % of poses on a single marker).

## 2.10 State estimation: EKF3 with external navigation

| Parameter | Value | Meaning |
|---|---|---|
| `EK3_SRC1_POSXY` | 6 | Horizontal position from ExtNav (the markers) |
| `EK3_SRC1_POSZ` | 6 | Height from ExtNav (not the barometer) |
| `EK3_SRC1_YAW` | 6 | Heading from ExtNav (compass off: `COMPASS_USE 0`) |
| `EK3_SRC1_VELXY`, `VELZ` | 0 | No external velocity; the EKF derives velocity |
| `VISO_TYPE` | 1 | MAVLink vision input |
| `VISO_DELAY_MS` | 60 | Camera-to-EKF delay compensation |
| `VISO_POS_M_NSE` / `VISO_YAW_M_NSE` | 0.05 m / 0.05 rad | Trust given to the marker pose |
| `GPS1_TYPE`, `FLOW_TYPE`, `RNGFND1_TYPE` | 0 | No GPS, no optical flow, no rangefinder |

- **How:** the IMU drives the prediction (attitude, velocity, position) at 400 Hz; every `VISION_POSITION_ESTIMATE`
  is fused at the time it was captured (the EKF runs on a delayed time horizon, 60 ms here), with an innovation gate
  that rejects inconsistent measurements. The Pi also sets an EKF origin, because without one ArduPilot publishes no
  local position indoors. → A14, A15, X5
- **Why no barometer/compass:** baro ±0.5 m swings in prop wash; compass uncalibrated, with "mag field" pre-arm
  warnings indoors. → H14, X2
- **Lesson:** raising `VISO_POS_M_NSE` to 0.08 made the EKF height lag the camera and bounce; 0.05 was used for the
  best run.

## 2.11 Terrain model and constant-clearance height profile

`line/terrain.py`. The map's `terrain:` list holds segments `[x0, x1, h]` (flat) or `[x0, x1, h0, h1]` (ramp).

1. `under(x, half)`: the highest surface anywhere in [x − half, x + half], with **half = footprint half-length
   0.12 m + edge margin 0.05 m**, so no part of the frame (plus a position-error margin) is ever below the clearance.
2. `raw(x) = under(x, half) + clearance`, sampled every 5 mm.
3. **Cone dilation:** z(x) = max over x′ of [raw(x′) − k·|x − x′|], with **k = climb rate / forward speed**
   (5 / 5.5 = 0.91 at the 12:22 run). Computed by two linear sweeps. The climb therefore starts early enough to be
   finished before the frame reaches a step, and the descent only begins after the frame has passed the edge. → A25

![Planned height profile and the height actually flown in the best real run (4 Dec 12:22). Lower plot: sideways offset](viva_figures/f3_profile_flight.png)

## 2.12 Trajectory generation and GUIDED setpoints

- **Legs:** (centre) → hold start 3 s → line → hold end 3 s (→ optional back → hold home). Each moving leg uses a
  **minimum-jerk** curve s(u) = 10u³ − 15u⁴ + 6u⁵, u = t/T, with **T = 1.875·L / v_max** so the peak speed equals
  v_max (formula sheet in Section 5).
- **Height:** at each tick, z = profile(x_commanded) and v_z = profile′(x)·v_x, so the vertical velocity feed-forward
  matches the slope.
- **Message:** `SET_POSITION_TARGET_LOCAL_NED`, frame `MAV_FRAME_LOCAL_NED`, position + velocity used, acceleration and
  yaw rate ignored, yaw held at the take-off heading; sent every 50 ms. If the pose is older than 0.3 s, the path
  clock stops and the velocity is set to zero (the drone holds). → I8, A22

![Minimum-jerk position and velocity profile](viva_figures/f6_minjerk.png)

## 2.13 ArduCopter control cascade

![Cascaded control in ArduCopter GUIDED mode, with our gains](viva_figures/f4_cascade.png)

| Loop | Gains used at the best run | Output |
|---|---|---|
| Horizontal position | `PSC_NE_POS_P 1.0` | Velocity demand |
| Horizontal velocity | `PSC_NE_VEL_P 2.0, I 0.5, D 0.5` | Acceleration demand → lean angle (≤ `ATC_ANGLE_MAX` 15°) |
| Vertical position | `PSC_D_POS_P 1.0` | Climb-rate demand |
| Vertical velocity / accel | `PSC_D_VEL_P 5.0`; `PSC_D_ACC_P 0.05, I 0.1` | Throttle |
| Attitude angle | `ATC_ANG_RLL_P / PIT_P 4.5` | Body-rate demand |
| Body rate | roll/pitch P 0.135, I 0.135, D 0.0036; yaw P 0.18 | Motor mix |

The velocity-loop I was halved (1 → 0.5) and D doubled (0.25 → 0.5) on 4 Dec, because the logs showed a slow
sideways swing (period 4–7 s, about ±10 cm) driven by the I-term with too little damping (`line/params_poshold.parm`).
→ A19, A20, A21

## 2.14 Flight state machine and safety layers

| Layer | Condition | Action |
|---|---|---|
| Pre-flight (2 s all OK) | ≥ 12 poses/s; ≥ 2 markers agree; height on stand within 3 cm of map; \|y\| ≤ 8 cm; camera yaw = mount yaw ±10°; EKF = markers ±3 cm, ±5°; EKF height offset steady; IMU tilt = camera tilt ±4° | Refuse to fly (→ I2) |
| Take-off | Not settled in 25 s | Land |
| In flight | Pose older than 0.3 s | Path pauses, drone holds |
| In flight | No pose for 1.5 s | Land |
| In flight | EKF vs markers > 25 cm for 0.5 s | Land |
| In flight | \|y\| > 25 cm; > 25 cm from the setpoint (not counting above it) | Land |
| In flight | > 25 cm above the plan or above max height, for 0.5 s | Land |
| In flight | Gear within min(4 cm, 0.4 × clearance) of the surface below, for 0.3 s | Land |
| In flight | x past last marker − end margin (50 cm) | Land |
| Pilot | Leaves GUIDED (SwC) | Script stops commanding at once, keeps sending vision |
| Autopilot | Setpoints stop 0.5 s (`GUID_TIMEOUT`) | Hold |
| Autopilot | No Pi heartbeat 2 s (`FS_GCS_ENABLE 5`) | Land |
| Autopilot | EKF lost position (`FS_EKF_ACTION 1`) | Land |
| Autopilot | RC lost (`FS_THR_ENABLE 3`) | Land |
| RC | SwA (`RC5_OPTION 31`) | Motor emergency stop |

<span class="verify">⚠ The battery failsafe was **off** at the best run (`BATT_LOW_VOLT 0`, `BATT_FS_LOW_ACT 0`),
although `line/params_line.parm` and some docs say it lands at 10.5 / 10.2 V. Check the board.</span>

## 2.15 The vision-terrain pipeline (`flight/`, simulator only)

- **Clearance source** (`clearance_sources/aruco.py`): every visible tile is sampled as points, levelled with the
  camera tilt and IMU attitude, and added to a **1-D terrain map** along x (`perception/terrain.py`, 1 cm bins, 95th
  percentile height per bin). Each new view is **registered in height** against the already-mapped overlap (median
  offset over smooth bins): "visual odometry in z", independent of the barometer. The surface heights are therefore
  **measured**, not typed in.
- **Height filter** (`perception/filter.py`): constant-velocity Kalman filter on the gear height (measurement σ 3 mm,
  acceleration σ 1 m/s², 4σ gate, re-initialise after 5 rejections, invalid after 0.5 s). → A29
- **Controller** (`flight/controller.py`): PID on the clearance error (kp 2, ki 1, kd 0.25) with saturation-based
  anti-windup, a **disturbance observer** that cancels the autopilot's vertical-velocity bias (first-order model,
  τ = 0.35 s), **climb-while-moving** (20 cm mode) or **stop-climb-go** (15/10 cm modes), uphill slope feed-forward
  v·tan θ, and a no-descent rule before close up-steps. Output: GUIDED velocity commands. Clearance sent as
  `DISTANCE_SENSOR` (logged only); barometer as EKF height.
- **Evidence:** 12/12 ArduCopter SITL flights completed with no floor violations; worst true clearance 12.1 cm in
  15 cm mode, 7.1 cm in 10 cm mode; clearance-estimate error RMS about 33 mm.

## 2.16 Simulation and test infrastructure

- **ArduCopter 4.7.3 SITL** in Docker (`sitl/ardupilot.sh`, `line/sim_line.sh`): the real autopilot code with the
  same parameters.
- **Simulated camera** (`sim/marker_camera.py`): projects each mapped marker's four corners from the simulator's
  **true** pose into the image, keeps those fully in view, unoccluded, facing the camera, not too oblique and ≥ 15 px,
  adds pixel noise, random misses and latency; the full pose code then runs exactly as on the drone. → I31
- **Python vehicle model** (`sitl/sim_vehicle.py`) for fast controller sweeps (`tools/robustness.py`).
- **pytest** suite: 13 test modules + `line/test_line.py` (135 passed, 5 failed, 1 skipped on 4 Dec; the 5 failures
  read the live camera geometry and map, which changed that day).

## 2.17 Timing summary

| Stage | Time |
|---|---|
| Exposure | 1.5–3 ms (fixed) |
| Detection + pose on Pi 4 (960×600) | ≈ 13 ms detection (config note) + pose solve |
| Pose age when used (12:22 log) | 38 ms median, 54 ms p95 |
| EKF delay compensation | 60 ms (`VISO_DELAY_MS`) |
| Setpoint period | 50 ms (20 Hz) |
| Autopilot inner loops | 2.5 ms (400 Hz) |
| ArduCopter vertical response | first-order τ ≈ 0.35 s (measured in SITL) |



# 3. What We Haven't Used: Alternative Approaches

Each entry is tagged: <span class="tag tried">Tried</span> = built by the team and tested (in SITL or on the bench),
then not used in the final flights; <span class="tag hypo">Not implemented</span> = a hypothetical alternative.

## 3.1 Stereo camera depth (SGBM + IR dot projector) <span class="tag tried">Tried (SITL)</span>

- **What / how:** two OV9281 cameras 60 mm apart, hardware-synchronised. After rectification, Semi-Global Block
  Matching finds the disparity d of every pixel; depth Z = f·B/d. An 850 nm IR dot projector adds texture to plain
  cardboard. Points were levelled, binned along x (95th percentile per 1 cm bin) and fed the same terrain map,
  Kalman filter and controller as section 2.15.
- **How it could simplify:** no markers needed; measures any surface, including unmarked boxes and vertical faces.
- **Advantages:** dense, marker-free terrain; true obstacle detection. SITL: 12/12 flights, min true clearance
  7.6 / 12.8 / 17.8 cm in 10 / 15 / 20 cm mode, RMSE 2.4–4.1 cm.
- **Disadvantages:** heavy computation (needed a Pi 5), needs the projector on plain cardboard, small 60 mm baseline
  limits accuracy at range, and it gives **no horizontal position**, so optical flow or another position source is
  still needed.
- **Why ours:** the team moved to a Pi 4 with one camera; markers give clearance, position and heading at once.
  Removed from the branch on 3 Dec (in git history, commit `e2b50b6` and earlier).

## 3.2 Optical flow + rangefinder for position (MTF-01) <span class="tag hypo">Not implemented in control</span>

- **What / how:** a downward camera measures pixel motion (flow); combined with the height from its built-in ToF
  range and the gyro, the EKF gets horizontal velocity (`EK3_SRC1_VELXY 5`).
- **How it could simplify:** position hold would no longer depend on markers being visible; marker dropouts would
  just pause the clearance input instead of removing the position.
- **Advantages:** configuration work, not programming; robust indoors over textured floors.
- **Disadvantages:** velocity only (position drifts slowly); the rangefinder may **not** be the primary terrain
  distance under the brief; poor on plain, shiny or dark surfaces.
- **Status:** not available when the design was fixed (1 Dec). An MTF-01 was later wired to TELEM2 (5 Dec) and
  verified, then set back to `FLOW_TYPE 0`, `RNGFND1_TYPE 0`. <span class="verify">⚠ Verify whether it stays off for
  the demo.</span>

## 3.3 Motion capture (OptiTrack) for position <span class="tag tried">Tried (SITL comparison, bench code)</span>

- **What / how:** cameras around the room track reflective markers on the drone; the pose is streamed to the Pi and
  sent to the EKF as ExtNav.
- **Advantages:** millimetre accuracy, works with no course markers in view. SITL: position RMS 5.1 mm vs 8.4 mm
  with ArUco; clearance RMSE identical (6.0 cm).
- **Disadvantages:** the lab restricts access to the MoCap room; does not exist outside the lab; does not measure
  the terrain (clearance still needs vision).
- **Why ours:** markers are self-contained and work on any course we can lay out; the clearance results were the
  same. Shelved on 2 Dec.

## 3.4 Depth camera (Intel RealSense D435, Luxonis OAK-D) <span class="tag hypo">Not implemented</span>

- **What / how:** an active-stereo or structured-light camera that outputs a depth image directly (computed on the
  camera's own chip).
- **Simplifies:** removes markers and on-board stereo computation; gives a dense terrain map and obstacle detection.
- **Disadvantages:** heavier (≈ 60–100 g), more expensive, minimum range ≈ 10–30 cm (close to our clearance), USB 3
  bandwidth and power on a Pi; still needs a position source.
- **Why ours:** not in the lab inventory; markers met the accuracy need at lower cost and weight.

## 3.5 Monocular depth networks (MiDaS, Depth Anything) <span class="tag hypo">Not implemented</span>

- **How:** a neural network predicts relative depth from one image.
- **Disadvantages:** scale-ambiguous (needs a metric reference), slow on a Pi 4 (seconds per frame without an
  accelerator), errors of several cm at best; unsuitable for 15 cm clearance control.

## 3.6 Visual-inertial odometry / SLAM (VINS-Mono, ORB-SLAM3, OpenVINS) <span class="tag hypo">Not implemented</span>

- **How:** tracks image features over time and fuses them with the IMU to get a metric, drifting pose; SLAM adds a
  map and loop closure.
- **Advantages:** no markers for position; works over textured scenes.
- **Disadvantages:** heavy for a Pi 4; drifts; fails over plain cardboard; tuning-intensive; still no direct
  clearance unless depth is added.
- **Why ours:** markers give an **absolute, drift-free** pose every frame with ~13 ms of computation.

## 3.7 AprilTag or ArUco boards instead of single ArUco markers <span class="tag hypo">Not implemented</span>

- **AprilTag (e.g. 36h11):** stronger error correction and fewer false positives, slower to detect, smaller cells for
  the same print size. ArUco 4×4 has the biggest cells → better at range and under blur.
- **ArUco GridBoard / one PnP over all markers:** solve a single pose from all visible corners (more points, one
  least-squares fit). Needs every marker's 3-D position to be very accurate; our map is ±1–3 cm, so a per-marker
  median with outlier rejection is more robust to a mis-surveyed marker.

## 3.8 Downward LiDAR / ToF / ultrasonic (TF-Luna, sonar) <span class="tag hypo">Not allowed as primary</span>

- Direct height measurement, trivially accurate — but the brief forbids it as the **primary** terrain distance. The
  TF-Luna (min range 0.2 m, ±6 cm) was considered only as a logged cross-check and then dropped.

## 3.9 PX4 instead of ArduPilot <span class="tag tried">Tried (early SITL)</span>

- The first software ran on PX4 v1.14. It does not fit in the 1 MB flash of this Pixhawk class, and in PX4 SITL the
  default range-as-height made the height estimate run away by ±1.5 m over boxes. Ported to ArduCopter on 28 Nov.

## 3.10 On-Pi clearance PID (velocity commands) instead of ArduCopter position control <span class="tag tried">Tried (SITL, `flight/`)</span>

- **What:** the Pi closes the clearance loop itself (PID + disturbance observer + step logic) and sends velocity
  commands (section 2.15).
- **Advantages:** reacts to *measured* terrain, including terrain not in any map; explicit stop-climb-go behaviour.
- **Disadvantages:** two loops in series (Pi PID on top of ArduCopter's velocity loop) need careful tuning against the
  autopilot's lag (τ ≈ 0.35 s) and vertical bias; velocity commands drift if the estimate is biased.
- **Why the flown version uses position setpoints:** ArduCopter's tuned position controller closes the loop on the
  EKF (which already contains the marker height); the Pi only plans. Simpler, and it flew on the real drone.

## 3.11 Model Predictive Control (MPC) <span class="tag hypo">Not implemented</span>

- Optimises the future trajectory over a horizon with constraints (climb rate, clearance ≥ floor). It would handle
  steps optimally, but needs a good vehicle model and more computation; our cone-dilated profile is a simple,
  provably safe stand-in that encodes the same constraint (climb rate vs speed).

## 3.12 Line-edge following <span class="tag hypo">Not implemented</span>

- Steering by the edges of a contrasting strip (classic line follower). Rejected: the markers already give the
  sideways offset y to about a centimetre.

## 3.13 Better compute (Pi 5, Jetson Orin Nano) <span class="tag hypo">Not implemented</span>

- Would allow full-resolution detection, stereo or neural depth and higher frame rates. Costs weight, power and
  money; the Pi 4 already ran marker detection at the camera's frame rate.



# 4. Viva Questions and Answers

Format of every answer: **Short answer** (say this first) → **Explanation** (≈ 2 minutes) → **Working** (only where a
formula or example helps) → **Cross-question** with a one-line reply.

## 4.1 Project Understanding

### P1. What is the exact problem statement of Project 3, and which control mode does it require? <span class="lvl b">Basic</span>

**Short answer.** Fly a UAV fully autonomously over a cardboard terrain course and keep a roughly constant clearance
above the local terrain, estimating the terrain with vision. Control mode: **fully autonomous** (manual only for
development and emergencies).

**Explanation.** The course has cardboard structures of different heights, widths, orientations and slopes. The
drone must rise and fall with the terrain: the goal is constant *terrain-relative* clearance, not constant global
altitude. Vision must be the **primary** clearance measurement; a downward ToF, LiDAR or ultrasonic sensor may not be.
The demonstration is: take off to the clearance, fly autonomously, detect the terrain with vision, hold the
clearance over different heights and slopes, finish and land safely. The evaluation focuses on vision-based terrain
estimation, clearance accuracy, response to height changes, robustness, autonomy, stability and experimental
analysis, and every team must submit flight logs and measured clearance-tracking error.

Our interpretation: a straight course of boxes (6, 12, 27, 35 cm tops at the best run) and two ramps, a 15 cm
clearance target, one camera reading ArUco markers glued on the surfaces, and a Pixhawk in GUIDED mode commanded by
a Raspberry Pi.

**Cross-question.** *Is a marker-based camera allowed as "vision"?* — Yes: the camera is the only terrain sensor; the
brief bans only downward ranging sensors as the primary measurement, and the team confirmed markers on the course
were allowed (`docs/aruco_design.md` §1).

### P2. What does "constant terrain-relative clearance, not constant global altitude" mean for our drone? <span class="lvl b">Basic</span>

**Short answer.** The landing-gear bottom must stay 15 cm above whatever surface is under it: 15 cm over the floor,
21 cm above the floor over the 6 cm box, 50 cm above the floor over the 35 cm box.

**Explanation.** Global altitude is height above a fixed reference (take-off point, sea level); a barometer or GPS
holds it. Terrain-relative clearance is height above the *local* surface, so the commanded altitude changes along the
course. In our code the drone's reference point is the bottom of the landing gear, its z is the height above the
floor, and clearance = z − (surface height under the footprint). Because the drone cannot jump vertically, it must
climb *before* the frame reaches a taller surface and descend only *after* the frame has passed an edge; our height
profile builds exactly that (→ A25). In the flight plot (Section 2) the planned height steps 35 → 21 → 27 → 42 → 50 →
15 cm above the floor while the clearance stays ≥ 15 cm under the whole footprint.

**Working.** clearance(x) = z_gear − max(surface over [x − 0.17, x + 0.17] m).

**Cross-question.** *Why use the highest surface under the footprint, not the one under the centre?* — Because any part
of the 24 cm frame can hit an edge; using the maximum guarantees no point of the frame is below the clearance.

### P3. What is the sensing constraint in the brief, and how does our design satisfy it? <span class="lvl b">Basic</span>

**Short answer.** Vision must be the primary terrain-distance measurement; no downward ToF/LiDAR/ultrasonic as primary.
Our only sensor for height, position and heading is the OV9281 camera; no rangefinder is configured
(`RNGFND1_TYPE 0`).

**Explanation.** The camera sees the ArUco markers; `solvePnP` gives the camera's distance and orientation relative to
each marker, from which the drone's height above that surface follows. That height goes to EKF3 as the **height
source** (`EK3_SRC1_POSZ 6`), so even the autopilot's altitude comes from vision. The barometer is not used, the
TF-Luna was dropped, and the MTF-01 (with its ToF) is disabled (`FLOW_TYPE 0`). The brief allows other sensors for
general state estimation, which is why using the IMU in the EKF is fine.

An honest caveat to be ready for: in the flown pipeline the *box heights* themselves come from the map file, and the
camera measures the drone's pose relative to markers at those heights (→ L2, X4). The `flight/` pipeline measures the
surface heights with the camera too, but it was verified only in simulation.

**Cross-question.** *Could you have added the MTF-01's rangefinder legally?* — Yes, as a secondary input or logged
cross-check, never as the primary clearance measurement.

### P4. Which clearance did we target, and why 15 cm instead of the 10 cm in the report draft? <span class="lvl b">Basic</span>

**Short answer.** 15 cm. The plan was 20 → 15 → 10 cm on the same software; on the real drone the height wobble,
the take-off overshoot and the safety margins made 15 cm the safe demonstration value.

**Explanation.** In simulation 10 cm worked (worst true clearance 7.1 cm, floor 5 cm), but with little margin. On the
real drone we saw frame-to-frame camera height jitter of ±3–4 cm in prop wash, single-frame jumps of 5–12 cm when only
2–3 markers were visible, a slow sideways swing, ArduCopter's take-off overshoot (~10 cm in SITL) and a vertical
response lag τ ≈ 0.35 s. The too-low safety check lands the drone if the gear is within 4 cm of a surface for 0.3 s;
at 10 cm the normal wobble would come close to that. 15 cm leaves ≥ 10 cm of real margin: in the best run the lowest
footprint clearance measured was 10.3 cm. `docs/SPECIFICATION.md` and `README.md` both name 15 cm as the target; the
software takes any value from 5 to 40 cm with `--height`. <span class="verify">⚠ The exact reason for choosing 15 cm is
not written down; the reasons above are inferred from the logs and docs.</span>

**Cross-question.** *What limits the lowest clearance?* — Height wobble, latency and the autopilot's vertical response,
not the camera: robustness sweeps showed 10 cm mode fails at 0.3 s latency or a 12 cm/s vertical bias.

### P5. In one sentence, how does our drone know its height above the box under it? <span class="lvl b">Basic</span>

**Short answer.** The camera sees ArUco markers of known size whose position on the course is known, `solvePnP` turns
each marker's four corners into the camera's 3-D position relative to it, and subtracting the surface height under the
footprint from the drone's height gives the clearance.

**Explanation.** The known 76 mm marker size fixes the scale, so one camera is enough (→ A4). Each marker gives the
camera position; the mount geometry moves it to the landing-gear bottom; the median over 4–6 markers removes outliers.
That z (height above the floor) is fused by EKF3 with the IMU. The flight code then compares z with the map's
surface height under the drone's footprint (± 17 cm) to get clearance and to plan the target height.

**Cross-question.** *What if a marker's surface height in the map is wrong?* — The drone's measured z is also referenced
to that marker, so a wrong marker z shifts the measured height by the same amount; the pre-flight check catches it on
the start stand (height must match the map within 3 cm).

### P6. What are the main subsystems, and which device runs each? <span class="lvl i">Intermediate</span>

**Short answer.** Vision (camera + detection + pose) and planning/safety run on the **Raspberry Pi 4**; state
estimation (EKF3), control loops and failsafes run on the **Pixhawk**; the **pilot's RC** is the override.

**Explanation.**

| Subsystem | Device | Code / setting |
|---|---|---|
| Image capture | OV9281 → Pi (CSI) | `camera/mono.py` |
| Marker detection, per-marker pose | Pi | `perception/aruco.py` |
| Drone pose (median fusion, jump filter) | Pi | `line/marker_pose.py`, `line/marker_feed.py` |
| State estimation | Pixhawk EKF3 | `EK3_SRC1_* = 6` (ExtNav) |
| Height profile + trajectory | Pi | `line/terrain.py`, `line/line_nav.py` (`Leg`) |
| Position/velocity/attitude control | Pixhawk | ArduCopter GUIDED, `PSC_*`, `ATC_*` |
| Safety | Pi + Pixhawk | `danger()`, `preflight()`; `FS_*` parameters |
| Manual override | RC | SwA kill, SwC mode |

The split keeps the fast, safety-critical loops (400 Hz attitude, motor mixing) on the real-time autopilot, while the
Pi does the heavy, non-real-time work (image processing) and decides *where* to go.

**Cross-question.** *What happens if the Pi stops?* — No setpoints → hold after 0.5 s; no vision → EKF loses position;
no heartbeat for 2 s → the Pixhawk lands (→ R5).

### P7. Walk through the complete pipeline, from a camera frame to a motor command. <span class="lvl i">Intermediate</span>

**Short answer.** Frame → ArUco corners → IPPE pose per marker → drone pose (median) → `VISION_POSITION_ESTIMATE` →
EKF3 → (in parallel) the Pi's path gives position + velocity setpoints → ArduCopter position → velocity → attitude →
rate loops → motor PWM.

**Explanation.**
1. The OV9281 captures a 1280×800 grey frame (fixed 1.5–3 ms exposure), downscaled to 960×600, timestamped.
2. `ArucoDetector` finds marker corners (sub-pixel); IDs not in the map are ignored.
3. `solvePnPGeneric(IPPE_SQUARE)` gives two poses per marker; the upward-facing one is kept (IMU roll/pitch).
4. Each marker's map position (x, y, z) turns its pose into a drone pose; the median of those within 5 cm is used;
   the lone-jump filter drops single-marker outliers.
5. The pose is sent at once as `VISION_POSITION_ESTIMATE` with the capture time.
6. EKF3 predicts with the IMU at 400 Hz and fuses the pose 60 ms in the past → position, velocity, attitude.
7. Every 50 ms the Pi computes x(t) on a minimum-jerk curve and z = profile(x), and sends
   `SET_POSITION_TARGET_LOCAL_NED`.
8. ArduCopter: position error × P → velocity demand; velocity PID → acceleration → lean angle and thrust; angle P →
   rate demand; rate PID → motor mixer → PWM to the four ESCs.

**Cross-question.** *Which part is closed-loop on the Pi?* — None of the control: the Pi is the sensor and the planner;
the loops close on the Pixhawk. The Pi's only feedback decisions are the hold/land safety rules.

### P8. What are our three tests, and why were they done in that order? <span class="lvl i">Intermediate</span>

**Short answer.** (1) Hover over the markers, (2) straight line at constant height over a flat floor, (3) straight line
over the boxes at constant clearance. Each proves one capability the next depends on.

**Explanation.** The hover proves the drone *knows where it is*: the marker pose, the EKF fusion and position hold
work (`line_nav.py --hover 20`). The flat line proves it can *move where it should*: trajectory, GUIDED setpoints and
the pose while moving (`--line 150`). The terrain run adds the *height changes*: the profile, the early climbs and the
too-low check (`--line 249 --map line/markers_terrain.yaml`). Moving on only after the current test passes isolates
faults: if the terrain run fails, the earlier tests have already ruled out the pose and the position loop. Results:
SITL hover 0.8 cm mean / 2.2 cm worst; SITL 2 m line 0.7 / 1.8 cm; real hover 4 Dec (z RMS 1.7 cm); real
out-and-back (45 cm); and the full terrain path at 12:22 on 4 Dec.

**Cross-question.** *What did the hover reveal that SITL did not?* — Height jitter of ±3–4 cm in prop wash (the settle
check had to use a 1 s mean), a loose camera bracket, and a slow sideways swing.

### P9. What does our terrain course look like? <span class="lvl b">Basic</span>

**Short answer.** A straight line of 50 ArUco markers (ids 0–49): a 20 cm start stand, four boxes (6, 12, 27, 35 cm at
the best run), a floor strip, then a ramp up (30.7°), a 27 cm box and a ramp down (28.3°).

**Explanation.** See the course table in section 2.5. Markers are spaced about 10 cm along the centre line, all arrows
along the course, first and last tile flush with each box's edges, glued flat, never on vertical faces. The drone starts
on the stand at x ≈ −8 cm (the origin is 15 cm before marker 0). Positions were surveyed from top-view photos by bundle
adjustment; each marker's z is its surface height. The map also holds the `terrain:` list of surfaces. The orange box
(20 cm long) is shorter than the drone's footprint, so the profile lifts the drone to the next box's height while still
over it. The ramp extension (markers 28–49) was added at 16:50 on 4 Dec; the best run (12:22) covered markers 0–27.
<span class="verify">⚠ The middle and tall boxes were re-measured on 5 Dec as 28.5 cm each (uncommitted map change). Quote
the values for the run you present.</span>

**Cross-question.** *Why no markers on vertical faces?* — The solver assumes markers face up (it picks the upward IPPE
solution and rejects views > 75° oblique); a face marker would be rejected or give a wrong pose.

### P10. What is the "course frame", where is its origin, and which way do its axes point? <span class="lvl b">Basic</span>

**Short answer.** x along the line (direction of the printed arrows), y to the **left**, z **up**, in metres; origin on
the floor at the start mark, under the drone's centre. Floor = z 0.

**Explanation.** It is a right-handed, z-up frame (like FLU for the world). The drone's reference point is the bottom
of the landing gear, so its z is the height above the floor; clearance = z − surface height. ArduPilot works in
**NED** (x north, y east, z down), so every vector is converted with F = diag(1, −1, −1) before sending
(→ I18). The yaw sent to the EKF is therefore the course-relative heading; there is no real north (compass off), and the
EKF origin is a fixed dummy GPS point set by the Pi. Since the camera looks out of the tail (mount yaw 180°), the
drone's body +x points backwards along the course: course yaw ≈ 180°.

**Cross-question.** *Why "y left" when ArduPilot uses "y right"?* — The marker maps were written in the z-up course
frame; one fixed matrix F converts both position and rotation, so the choice does not matter as long as it is
consistent (the pre-flight check verifies EKF = markers).

### P11. Which program flew the real terrain course, and why that one? <span class="lvl i">Intermediate</span>

**Short answer.** `line/line_nav.py`. It was the program already proven on the real drone in the hover and line tests,
and it lets ArduCopter's tuned position controller fly the height profile, with the height in the EKF coming from the
markers.

**Explanation.** `flight/main.py` (vision-measured terrain map + on-Pi PID with velocity commands) was built and verified
in SITL before the real-drone work, but the spec lists it as "not yet set up on the Pi". The real-drone debugging (camera
calibration, mount geometry, EKF settings, failsafes, jump filter) was all done in `line_nav.py` on 3–4 Dec, so the
terrain capability was added there: a `terrain:` list in the map and a height profile in `line/terrain.py`. This was the
fastest path to a working demo before the evaluation week. <span class="verify">⚠ The repository does not record this
decision explicitly; the reason above is inferred from the commit history.</span>

**Cross-question.** *What did you give up?* — The camera-measured terrain heights of `flight/`: in `line_nav.py` the box
heights come from the map (→ L2).

### P12. Which brief deliverables did we fully meet, which partly, and which not at all? <span class="lvl i">Intermediate</span>

**Short answer.** Met: vision system, clearance estimation, state estimation, autonomous navigation, take-off/land,
flying over different heights. Partly: vision-based *terrain* estimation (heights from the map in the flown pipeline),
measured tracking error (vision-referenced, no independent ground truth), sloped sections (in code and SITL, no
completed real ramp run in the logs).

**Explanation.**

| Deliverable | Status | Evidence |
|---|---|---|
| Vision system observing the terrain | Met | OV9281 at 41.6°, portrait |
| Vision-based terrain detection/estimation | Partly | Heights measured by vision in `flight/` (SITL); from the map in `line/` |
| Terrain-relative clearance estimate | Met | z (vision) − surface under footprint |
| State estimation | Met | EKF3 + ExtNav from markers |
| Terrain-clearance controller | Met | Height profile + ArduCopter position control |
| Autonomous navigation | Met | 249 cm path, 12:22 run, auto-land |
| Measured clearance-tracking error | Partly | Profile tracking 2.4 cm RMS from the camera log; no tape/video ground truth |
| Sloped sections | Partly | Ramp-aware pose and profile; ramps not in the best run <span class="verify">⚠ verify any ramp flight</span> |
| Finish and land safely | Met | Auto-landing; failsafe landings worked |

**Cross-question.** *What would you do to close the gaps?* — Feed the `flight/` measured terrain into the profile, and
record side-view video against a tape for ground truth.

### P13. What was our best real flight, and what exactly did it demonstrate? <span class="lvl i">Intermediate</span>

**Short answer.** 4 Dec, 12:22: take-off from the 20 cm stand to 35 cm, a 249 cm path over the 6 / 12 / 27 / 35 cm
boxes and onto the floor in 85 s at 5.5 cm/s, automatic landing; start and end points held within 1.4 / 1.3 cm.

**Explanation.** Command: `line_nav.py --line 249 --speed 5.5 --map line/markers_terrain.yaml` (defaults: 15 cm
clearance, 5 cm edge margin, 50 cm end margin). From the Pi log (`line/logs/pi/line_20261204_122242.csv`): height vs
the commanded setpoint **1.6 cm RMS** along the line (2.4 cm RMS vs the profile at the measured x; 95 % of errors
< 4.4 cm); sideways **4.6 cm RMS** (max 16 cm); lowest clearance under the footprint **10.3 cm** (5th percentile
12.7 cm) against 15 cm planned; EKF vs markers 1.1 cm mean; median 5 markers per pose, pose age 38 ms. It demonstrated
take-off to clearance, autonomous flight, climbs before each box, descent after the tall box and a safe landing:
items 1, 2, 4, 5, 6 and 8 of the expected demonstration. Conditions: daylight, freshly charged battery,
`VISO_POS_M_NSE 0.05`.

**Cross-question.** *Why did evening flights with the same command fail?* — The battery sagged to ~9.8 V in hover and
`VISO_POS_M_NSE` had been raised to 0.08; the height bounce grew until the "too high" check landed the drone (→ R13).

### P14. What is the human pilot's role during an autonomous run? <span class="lvl b">Basic</span>

**Short answer.** The pilot gives the start signal by flipping SwC to GUIDED, watches, and can take over at any moment
(SwC to Loiter/Stabilize) or stop the motors (SwA). The pilot never steers during a valid run.

**Explanation.** After the pre-flight checks pass and the operator types `go`, the script waits for GUIDED; that switch
flip is the start signal, so the drone never arms without the pilot's action. The script then arms, takes off, flies and
lands by itself. If the pilot leaves GUIDED, the script stops commanding at once but keeps sending vision positions,
because Loiter needs them (`FS_OPTIONS 16` means no GCS failsafe action in pilot modes). In GUIDED there is no stick
override, so the mode switch is the takeover. SwA (`RC5_OPTION 31`) is a motor emergency stop. The brief allows manual
control for development and emergencies only; the graded run is autonomous.

**Cross-question.** *Why Stabilize, not Loiter, as the safe takeover?* — Loiter and AltHold need the marker position and
height; if vision is the problem, only Stabilize (pure attitude control) is guaranteed to work.

## 4.2 Hardware and Components

### H7. Why is the camera tilted about 42° down, turned to portrait, and looking out of the tail? <span class="lvl i">Intermediate</span>

**Short answer.** The tilt lets the camera see the course *ahead* (boxes before they arrive) and still see the markers
near the drone; portrait puts the long image side along the course, so 7–11 markers are in view; the tail is simply
where the camera is mounted (mount yaw 180°), so the drone flies tail-first.

**Explanation.** A mount study (`docs/aruco_design.md` §4) compared tilts: straight down sees a box only when already over
it; 60° landscape saw a 15 cm box too late in 10 cm mode; **45° portrait** saw it ≥ 37 cm before the frame reached it and
kept 7–11 markers in view even with 15 cm of sideways drift. More markers → a robust median and no single-marker poses.
The real bracket ended at **41.6°** (measured with the pre-flight IMU-vs-camera tilt comparison). The camera board sits on
the side opposite the Pixhawk's arrow; rather than rotate the Pixhawk, the code has `mount_yaw_deg: 180`. A wrong value
would turn the vision heading by 180° and make the EKF steer the wrong way (a fly-away), so the pre-flight check requires
the camera heading to equal the mount yaw within 10°.

**Working.** At 15 cm clearance the lens is ~20 cm above the floor; the optical axis hits the floor 0.20 / tan 41.6° ≈
23 cm ahead of the lens.

**Cross-question.** *What is the downside of tilting?* — Far markers are small and oblique, so less accurate (error ∝ Z²);
markers > 75° oblique or < 15 px are rejected, and the median favours the many near ones.

### H14. Why did we turn off the compass and the barometer as EKF sources? <span class="lvl i">Intermediate</span>

**Short answer.** Both are unreliable indoors at our scale: the barometer swung ±0.5 m and drifted up to +2.4 m in prop
wash, and the compass was uncalibrated and disturbed by motors, wiring and the building's steel. The markers give better
height and heading.

**Explanation.** We need centimetre-level height for 15 cm clearance. A barometer resolves roughly 10 cm at best and is
disturbed by prop wash, ground effect and air movement; the 1 Dec logs showed the swings and drift. With
`EK3_SRC1_POSZ 6` the height comes from the markers (cm-level, absolute, ~30 Hz). For heading, the compass had large
offsets and a "Check mag field" pre-arm warning; indoors the magnetic field is distorted. The markers' arrows give the
heading directly relative to the course (`EK3_SRC1_YAW 6`, `COMPASS_USE 0`), which is the frame we actually fly in.
The cost: with no markers there is neither height nor heading in the EKF, so the drone must hold and then land
(→ R1); AltHold and Loiter also need the markers, and only Stabilize works without them.

**Cross-question.** *Is the barometer completely ignored?* — As a height source, yes (`EK3_SRC1_POSZ 6`); ArduPilot still
reads and logs it.



## 4.3 Algorithms and Technical Concepts

### A1. What is an ArUco marker, and how is its ID encoded? <span class="lvl b">Basic</span>

**Short answer.** A square black-and-white fiducial: a black border around an n×n grid of black/white cells. The cells
are the bits of a code word from a dictionary; the word's index is the ID. Ours: DICT_4X4_50 (4×4 = 16 bits, 50 IDs).

**Explanation.** The black border makes the square easy to find (strong edges, four corners); the inner grid identifies
it. The dictionary's code words are chosen so that any two are far apart in Hamming distance, also under 90° rotations,
so (a) a bit or two misread can still be corrected or rejected, and (b) the marker's rotation is unique: we know which
corner is "top-left", so the arrow direction (marker +y) is known. That gives a full orientation, not just a position.
A white quiet zone around the border (our tile border ~8.5 mm) is needed for detection. We chose the 4×4 dictionary
because, for a given printed size, it has the biggest cells, so markers stay readable when small, far, oblique or
slightly blurred; 50 IDs were enough for one marker every 10 cm along a 5 m course (ids 0–49).

**Cross-question.** *What happens if two markers on the course had the same ID?* — The pose would be computed from the
wrong map position; `load_map()` refuses a map with a duplicate ID for this reason.

### A3. How does OpenCV detect an ArUco marker? <span class="lvl i">Intermediate</span>

**Short answer.** Adaptive thresholding → contour extraction → keep convex four-sided polygons → warp each candidate to a
square (homography) → read the cell bits → check the black border → match the bits against the dictionary in all four
rotations → refine the corners to sub-pixel accuracy.

**Explanation.** (1) Adaptive thresholding (several window sizes) turns the grey image into black/white, robust to uneven
light. (2) Contours are found and approximated by polygons (Douglas–Peucker); only convex quadrilaterals of reasonable
size and perimeter are kept. (3) Each candidate is perspective-rectified to a canonical square using the homography of its
four corners, and divided into (4 + 2) × (4 + 2) cells; Otsu's threshold classifies each cell. (4) The outer ring must be
black; the inner 4×4 bits are compared with each dictionary word in four rotations; within the allowed Hamming distance,
the ID and the rotation are accepted. (5) We enabled `CORNER_REFINE_SUBPIX`, which moves each corner to the precise
intensity-gradient location; sub-pixel corners directly improve the distance estimate (→ M3). On the Pi 4 this runs in
about 13 ms per 960×600 frame. The code supports both the new `ArucoDetector` API and the older `detectMarkers` (OpenCV
< 4.7 on Raspberry Pi OS).

**Cross-question.** *Why does the light matter so much?* — With wrong exposure the thresholding fails (washed-out squares
or black-on-black); daylight needed 1.5 ms / gain 1, evening 3 ms / gain 2, otherwise 0–1 markers were found.

### A4. How do we estimate depth with only one camera? <span class="lvl b">Basic</span>

**Short answer.** Using the marker's **known physical size** (76 mm). A pinhole camera's image size of an object is
inversely proportional to its distance, so knowing the true size fixes the scale that a single camera otherwise lacks.

**Explanation.** One camera alone cannot tell a small near object from a big far one. A marker removes that ambiguity:
its corners are known 3-D points (a 76 mm square), and their pixel positions give, through PnP (→ A5), the full 6-DoF
transform between camera and marker, including the distance. Intuitively Z ≈ f·S/s (focal length × real size / image size):
a marker 129 px wide is about 30 cm away. The pose also gives the viewing angle, so the camera's height above the marker's
plane follows. Combining it with the marker's surveyed position on the course and the camera's mount on the drone gives the
drone's height above the floor and thus the clearance. We do this for every visible marker and take the median.
There is no stereo, no depth map and no neural depth.

**Working.** Z = f·S / s = 511 px × 0.076 m / 129 px ≈ 0.30 m (→ M2).

**Cross-question.** *What if the printed size is wrong?* — Every distance scales by the same factor: printed at 95 %
(76 mm) but configured as 80 mm would read every height 5 % too high; we measured the print and set 0.076.

### A5. What is the Perspective-n-Point (PnP) problem, and what does `solvePnP` return? <span class="lvl i">Intermediate</span>

**Short answer.** Given n known 3-D points on an object and their 2-D image positions, plus the camera intrinsics, find the
camera's rotation and translation relative to the object. `solvePnP` returns a rotation vector `rvec` and a translation
`tvec`: the transform from the object (marker) frame to the camera frame.

**Explanation.** The projection model is s·[u v 1]ᵀ = K·(R·X + t). Each point gives two equations; with ≥ 4 points the
6 unknowns (3 rotation, 3 translation) are solvable, usually by a closed-form initial solution followed by minimising
reprojection error. For our marker the 4 object points are the corners (±S/2, ±S/2, 0), and the image points are the
detected sub-pixel corners, undistorted with the calibration. `rvec` is converted to a matrix R with Rodrigues' formula;
`tvec` = t is the marker centre in camera coordinates (metres), so ‖t‖ is the distance and R's third column is the marker's
normal. We use `solvePnPGeneric`, which returns **all** candidate solutions with their reprojection errors, because a
planar square has two (→ A7). From R and t we invert to get the camera's pose in the marker frame: −Rᵀt (→ M7).

**Cross-question.** *Why must the image points be undistorted?* — PnP assumes a pinhole camera; our 110° lens has strong
barrel distortion (k1 = −0.40), which would bend the corners and bias the pose. OpenCV undistorts using the distortion
coefficients passed to `solvePnP`.

### A7. Why does a flat marker give two pose solutions, and how do we choose the right one? <span class="lvl a">Advanced</span>

**Short answer.** For a small planar square, two different orientations (mirrored about the line of sight) project to
almost the same four image corners; IPPE returns both. We keep the one whose normal points most **upward** in a level
frame built from the IMU's roll and pitch, because every marker lies on an upward-facing surface.

**Explanation.** This "planar ambiguity" is strongest when the marker is small, far or seen nearly face-on: the two
solutions differ by a tilt flip, and noise decides which has the lower reprojection error. Choosing by reprojection error
alone would sometimes pick the flipped pose, which gives a very wrong camera position. Our rule: rotate each solution's
normal (R's third column) into the level frame using the camera mount rotation and the IMU attitude
(`mono_camera_rotation(cam, roll, pitch)`), and score it by its upward component n·ẑ. The higher score wins. A marker
whose best score is below **0.3** (normal more than ~72° from vertical) is rejected, as are views more oblique than
**75°** and markers smaller than **15 px**, where the corners are unreliable. Ramps up to 45° still pass. A wrong mount
tilt in the config would mis-score markers; the pre-flight check (IMU tilt vs camera tilt within 4°) catches that.

**Working.** score = (R_level_cam · R[:, 2]) · (0, 0, 1); keep argmax; reject if < 0.3.

**Cross-question.** *What if the drone tilts a lot?* — The IMU attitude is included in the level frame, so the choice still
works; with ATC_ANGLE_MAX 15°, tilts stay far from the threshold.

### A8. What role does the ArUco marker play in our system? <span class="lvl b">Basic</span>

**Short answer.** The markers are passive paper landmarks that give the camera everything: the drone's **x** (which marker,
and its mapped position), **y** (offset from the centre line), **height/clearance** (distance via the known size), and
**heading** (the printed arrow's direction), plus roll and pitch.

**Explanation.** Each marker has a unique ID and a surveyed position (x, y, z) in the map. Seeing one marker gives the
camera's full 6-DoF pose relative to it, therefore relative to the course. This replaces three sensors we could not use
indoors: GPS (position), barometer (height) and compass (heading). The surface each marker is glued on also defines where
the terrain is: in the flown pipeline the map's surface heights; in the `flight/` pipeline the tile points measured by the
camera build the terrain map. The markers are therefore also the **terrain signposts**: a surface without markers is
invisible to the drone. They are never on vertical faces and must lie flat and stay glued in the prop wash.

| From the image | Gives |
|---|---|
| Marker ID + its map position | x along the course |
| Position in the image (left/right) | y offset |
| Size in the image (known 76 mm) | distance → height, clearance |
| Shape distortion / arrow direction | roll, pitch, heading |

**Cross-question.** *Does the drone need a marker under it?* — No: it needs markers in view, which are mostly ahead of it.
The pose is the camera's pose, valid wherever the camera is.

### A9. How does the system estimate the drone's full 6-DoF pose from one marker? <span class="lvl i">Intermediate</span>

**Short answer.** PnP gives the marker's pose in the camera frame (R, t). Inverting gives the camera's pose relative to the
marker; the marker's map pose turns that into the camera's pose on the course; the fixed mount transform turns the camera
pose into the pose of the drone's landing-gear point.

**Explanation.** Three chained transforms (`PoseSolver.from_marker`):

```eq
R_course_cam  = R_cm · Rᵀ
p_cam         = p_m + R_cm · (−Rᵀ t)
R_course_body = R_course_cam · R_body_camᵀ
p_gear        = p_cam − R_course_body · o_body
```

R_cm is the marker's orientation on the course (flat: marker x → course −y, marker y (arrow) → course +x, normal → up; on a
ramp it is tilted by the ramp slope). R_body_cam encodes tilt 41.6°, portrait, mount roll 3.9° and mount yaw 180°;
o_body = lens offset (9 cm along the look direction, 5 cm up) from the gear-bottom point. The result is position (x, y, z)
plus a rotation from which roll, pitch and yaw are extracted. Every visible marker gives one such pose; they are fused by
median (→ A10).

**Cross-question.** *Which angle does the EKF use from this pose?* — Only yaw (`EK3_SRC1_YAW 6`); roll and pitch come from
the IMU, which is far better at those.

### A10. Why do we take the median of all markers' poses and drop those more than 5 cm from it? <span class="lvl i">Intermediate</span>

**Short answer.** The median ignores a minority of bad markers (misread, flipped, mis-surveyed), where a mean would be
pulled by them. Then markers more than 5 cm from the median are discarded and the median of the rest is used; the
number that agree (n) is a quality measure.

**Explanation.** Typical per-marker errors are millimetres to ~2 cm (noise, calibration, map survey ±1–3 cm). A flipped
IPPE solution or a wrong ID can be 10+ cm off. The component-wise median of N positions has a breakdown point of 50 %:
fewer than half the markers being wrong cannot move it far. The 5 cm gate is larger than normal disagreement and smaller
than gross errors. If nothing is within 5 cm, no pose is output. The surviving rotations are averaged (mean of the matrices,
projected back to a rotation with SVD). The pre-flight check needs ≥ 2 agreeing markers, and the lone-jump filter treats a
1-marker pose with suspicion. In the best run the median was 5 markers per pose; 6 % of poses rested on one marker.

**Cross-question.** *Why not weight near markers more?* — That would be better (near markers are more accurate, error ∝ Z²);
we kept the simple, robust median. It is a clear possible improvement.

### A12. What is camera calibration, which parameters does it estimate, and why use a ChArUco board? <span class="lvl i">Intermediate</span>

**Short answer.** Calibration finds the camera's intrinsic matrix K (focal lengths fx, fy and principal point cx, cy) and
lens distortion coefficients (k1, k2, p1, p2, k3). ChArUco combines chessboard-corner precision with ArUco IDs, so
partial views near the image edges still work, which matters for our 110° lens.

**Explanation.** Without calibration every distance is wrong by the focal-length error, and distortion bends lines towards
the edges. The procedure: hold the printed board (5×7 squares of 35 mm, DICT_5X5_100, a dictionary not used on the
course) at many positions and angles; OpenCV detects the corners, knows their 3-D board coordinates, and solves for K, the
distortion and each view's pose by minimising reprojection error. Our result: fx = 681.8, fy = 642.8, cx = 625.8,
cy = 440.5 px at 1280×800 (f ≈ 511 px at 960 px), k1 = −0.40 (strong barrel), **RMS 1.05 px** from 27 views. It is
marked **interim**: only one board orientation and the image centre were covered; target < 0.5 px. It was checked on the
floor (height 10.4 vs 10.5 cm). The calibration also records `rotate_180`, and loading refuses a mismatch, because flipping
the image changes K.

**Cross-question.** *How does calibration error show up?* — A 2 % focal error → 2 % distance error (≈ 6 mm at 30 cm);
poor edge calibration bends far-off-centre markers, which the median partly absorbs.

### A14. What is an Extended Kalman Filter (EKF), and why does ArduPilot use one? <span class="lvl b">Basic</span>

**Short answer.** A recursive estimator that predicts the state with a (non-linear) motion model and corrects it with each
measurement, weighting the two by their uncertainties; "extended" means it linearises the non-linear models around the
current estimate. ArduPilot uses it to fuse fast-but-drifting IMU data with slow-but-absolute sensors.

**Explanation.** Predict: x̂⁻ = f(x̂, u), P⁻ = F P Fᵀ + Q. Update: K = P⁻Hᵀ(HP⁻Hᵀ + R)⁻¹, x̂ = x̂⁻ + K(z − h(x̂⁻)),
P = (I − KH)P⁻. ArduPilot's EKF3 has 24 states: attitude quaternion, velocity, position, gyro and accelerometer biases,
earth and body magnetic field, and wind. The IMU (gyro + accelerometer) drives the prediction at high rate; GPS,
barometer, compass, optical flow or external navigation correct it. For us the corrections are only the marker pose
(position, height, yaw). The filter gives smooth position **and velocity** (which the velocity loop needs), bridges short
gaps, compensates measurement delay, and rejects outliers with an innovation gate.

**Cross-question.** *What is the innovation?* — z − h(x̂⁻), the difference between the measurement and what the filter
predicted; if it is too large compared with its expected variance, the measurement is rejected.

### A15. What does EKF3 fuse in our setup, and what do the `EK3_SRC1_*` settings mean? <span class="lvl i">Intermediate</span>

**Short answer.** IMU for prediction, plus external navigation (the marker pose) for horizontal position (`POSXY 6`),
height (`POSZ 6`) and yaw (`YAW 6`); no velocity sources (`VELXY 0`, `VELZ 0`); no GPS, compass, barometer height, flow or
rangefinder.

**Explanation.** ArduPilot lets you choose the source of each quantity in "source set 1": 1 = baro, 3 = GPS, 5 = optical
flow, 6 = ExtNav, 0 = none. ExtNav arrives as `VISION_POSITION_ESTIMATE` because `VISO_TYPE 1`. Related settings:
`VISO_DELAY_MS 60` (the measurement is 60 ms old; → X9), `VISO_POS_M_NSE 0.05` (5 cm position noise),
`VISO_YAW_M_NSE 0.05` rad (~3°), `GPS1_TYPE 0`, `COMPASS_USE 0`, `FLOW_TYPE 0`, `RNGFND1_TYPE 0`, `ARMING_NEED_LOC 0`.
The Pi sends `SET_GPS_GLOBAL_ORIGIN` at start-up, since otherwise the EKF has no origin indoors and publishes no local
position. The noise parameter is a trade-off: 0.03 made the EKF follow every noisy frame (heights jumped up to 11 cm with
one marker); 0.08 made the height lag the camera and the height loop bounce; 0.05 worked at the best run.

**Cross-question.** *Why no velocity from the vision?* — We send only positions; the EKF differentiates them consistently
with the IMU. Sending velocity would need differentiating a noisy 30 Hz pose on the Pi.

### A19. How are position, velocity and acceleration controlled, and where? <span class="lvl i">Intermediate</span>

**Short answer.** All three loops run on the **Pixhawk** in ArduCopter's position controller. The Pi sends a position
target with a velocity feed-forward; ArduCopter turns position error into a velocity demand (P), velocity error into an
acceleration demand (PID), and acceleration into lean angle and thrust. We do not command acceleration directly.

**Explanation.** Horizontally: v_demand = v_ff + `PSC_NE_POS_P` (1.0) × position error; a_demand = PID(v_demand − v)
with P 2.0, I 0.5, D 0.5; the acceleration becomes a lean angle (limited to 15°). Vertically: climb rate = v_z,ff +
`PSC_D_POS_P` (1.0) × height error; acceleration demand from `PSC_D_VEL_P` 5.0; throttle from the acceleration PID (P 0.05,
I 0.1) around the learned hover throttle (~0.35). The feedback comes from EKF3, i.e. from the markers + IMU. Our message
sets the type mask to use position and velocity and ignore acceleration and yaw rate. On the Pi, the path generator decides
*where* to be (minimum-jerk x, profile z) and *how fast* (its derivative), but it does not close a feedback loop; its only
feedback reaction is safety (hold/land).

**Cross-question.** *Why did you change the velocity I and D gains?* — Logs showed a slow ±10 cm sideways swing (4–7 s
period) from the I-term with little damping; I was halved to 0.5 and D doubled to 0.5.

### A20. Explain ArduCopter's control cascade. <span class="lvl i">Intermediate</span>

**Short answer.** Nested loops, each faster than the one outside it: position P → velocity PID → acceleration →
attitude-angle P → body-rate PID → motor mixer. Outer loops set targets for inner loops.

**Explanation.** (See the cascade figure in section 2.13.) A quadrotor can only make thrust along its body z-axis and torques
about its three axes, so to move sideways it must tilt. Hence: position error → desired velocity → desired acceleration →
desired tilt (and total thrust) → desired body rates → motor torques. The innermost rate loop (gyro feedback at 400 Hz,
P 0.135, I 0.135, D 0.0036 on roll/pitch) rejects fast disturbances; the angle loop (P 4.5) holds the attitude; the
position/velocity loops run on EKF estimates at the slower update rate. The cascade works when each inner loop is several
times faster than its outer loop, so the outer loop can treat it as nearly instantaneous. Limits: lean angle ≤ 15°
(`ATC_ANGLE_MAX`), and the mixer has to share authority between thrust and torques: our yaw imbalance consumed yaw headroom
(yaw output stuck near +0.2).

**Cross-question.** *Where do the gains come from?* — Rate and angle gains: ArduCopter defaults adjusted for the frame;
position gains: tuned from our logs (`line/params_poshold.parm`).

### A21. How does the system keep attitude stable? <span class="lvl i">Intermediate</span>

**Short answer.** Entirely on the Pixhawk: the gyro and accelerometer feed the AHRS/EKF; a 400 Hz rate PID and an angle P
loop drive the motors; vision is not involved in attitude, so stability does not depend on the camera.

**Explanation.** The rate loop compares measured body rates with demanded rates and corrects within milliseconds; the angle
loop turns attitude error into rate demands. Additional stabilising settings: `MOT_THST_HOVER` learned (~0.35; hover throttle
learning `MOT_HOVER_LEARN 2`), battery-voltage compensation so the same command gives the same thrust as the battery sags,
`AHRS_TRIM_X/Y` set from logs so "level" matches the thrust axis (the drone had slid 12 cm on lift-off before), and
`ATC_ANGLE_MAX 15` to keep motions gentle. What threatened stability on the real drone: vibration (VibeZ 15–16 m/s², clipping
in bad flights), the CCW/CW motor imbalance using up yaw authority, a forward CG, and battery sag. These were diagnosed from
the Pixhawk logs (PWM per motor, VIBE, RATE).

**Cross-question.** *What would vibration do?* — Accelerometer clipping corrupts the EKF's vertical acceleration, so the height
estimate drifts and the height loop climbs (→ R13).

### A22. What is GUIDED mode, and why send position + velocity setpoints instead of velocity only? <span class="lvl i">Intermediate</span>

**Short answer.** GUIDED is ArduCopter's mode for a companion computer to send targets over MAVLink. Position + velocity
means the drone follows the planned path with a feed-forward speed *and* corrects any position error; velocity-only
commands would let errors accumulate into drift.

**Explanation.** With `SET_POSITION_TARGET_LOCAL_NED` we send the position on the path and its time derivative. The velocity
part makes the drone move without needing an error to build up first (no lag); the position part pulls it back onto the path
whenever it is pushed off (wind, prop wash, imbalance). Velocity-only commanding integrates every error: if the drone
under-shoots for a while, the lost distance is never recovered, and a biased velocity estimate becomes a steadily growing
position error. GUIDED also has safety behaviour we rely on: setpoints older than 0.5 s (`GUID_TIMEOUT`) → stop and hold.
Two GUIDED quirks were found in SITL: ArduCopter does not lift off from velocity setpoints (we use `MAV_CMD_NAV_TAKEOFF`),
and setpoints during motor spool-up cancel the take-off, so none are sent until the take-off has settled.

**Cross-question.** *Is there pilot stick override in GUIDED?* — No; the takeover is the mode switch.

### A25. What is the "cone dilation" in `Terrain.profile()`, and how does it make the drone climb before a step? <span class="lvl a">Advanced</span>

**Short answer.** It replaces the stepped target raw(x) = highest surface under the footprint + clearance by the lowest
curve that is ≥ raw everywhere and never rises or falls faster than k = climb rate / speed per metre of travel. Every step
then turns into a ramp that *ends* at the step (on the way up) or *starts* after it (on the way down).

**Explanation.** z(x) = max over x′ of [raw(x′) − k·|x − x′|]: each point of raw throws a "cone" of slope k, and the
profile is their upper envelope. It is computed in O(N) with two sweeps (forward: z[i] = max(z[i], z[i−1] − k·Δx);
backward: the same reversed). Because raw already uses the footprint window (±12 cm + 5 cm margin), the frame is at the new
height before its front edge reaches the box, and on the way down the descent begins only after the rear edge has left the
box. k ties the geometry to the dynamics: if the drone flies at v = 5.5 cm/s and may climb at 5 cm/s, then k = 0.91, and the
vertical speed demanded (k·v) never exceeds the allowed climb rate. Faster flight automatically makes the ramp longer.
The vertical velocity feed-forward is profile′(x)·v_x.

**Working.** Tall box starts at x = 1.356 m (35 cm): with the 17.5 cm window, raw = 50 cm from x ≈ 1.18 m. The profile reaches
50 cm there and starts rising from 42 cm (middle box + 15) 8 cm / 0.91 ≈ 9 cm earlier, at x ≈ 1.09 m (visible in the flight plot).

**Cross-question.** *Why not just command the step and let ArduCopter climb?* — The autopilot lags (τ ≈ 0.35 s) and is
rate-limited; the frame would hit the box edge before reaching the height.

### A29. What does the `HeightFilter` Kalman filter track, and why height rather than clearance? <span class="lvl i">Intermediate</span>

**Short answer.** In the `flight/` pipeline it tracks the drone's **gear height and vertical rate** with a constant-velocity
model, because height changes smoothly while clearance jumps by design at every box edge. Clearance = filtered height −
mapped surface under the footprint.

**Explanation.** State x = [h, ḣ]; F = [[1, Δt], [0, 1]]; process noise from white acceleration (σ = 1 m/s²);
measurement noise σ = 3 mm. If the filter tracked clearance, a box edge (a sudden 10 cm jump) would look like a huge,
impossible measurement: the gate would reject it, or the filter would smooth it and lag; its derivative would kick the PID's
D term. Tracking height avoids both: the controller's D term uses ḣ, smooth at edges. Robustness: a measurement whose
innovation exceeds **4σ** is rejected; after **5 rejections in a row** the filter re-initialises on the measurement (it was the
filter that was wrong); if nothing is accepted for **0.5 s** the output is flagged invalid → hover, then land. Note: the
flown `line/` pipeline uses EKF3 for this role instead.

**Cross-question.** *Why constant velocity, not constant acceleration?* — The drone's vertical motion between frames (~33 ms) is
well described by constant velocity plus random acceleration; a higher-order model adds lag and noise for no gain.



## 4.4 Implementation and Working

### I2. What does the pre-flight check verify before arming, and why is each check there? <span class="lvl i">Intermediate</span>

**Short answer.** That vision, the map, the camera geometry and the EKF all agree, continuously for 2 s, before the drone
may arm. Each check catches a specific set-up mistake that would otherwise surface in the air.

**Explanation.** `preflight()` prints a status line twice a second and passes only when every check holds for 2 s (gives up
after 120 s):

| Check | Threshold | Catches |
|---|---|---|
| Pose rate | ≥ 12 poses/s | Bad light, focus, camera fault, CPU overload |
| Markers agreeing | ≥ 2 | Pose resting on one marker (no cross-check) |
| Height on the start surface | within 3 cm of the map (stand 20 cm) | Wrong camera height/tilt, marker size, calibration or map heights |
| Sideways offset | \|y\| ≤ 8 cm | Drone not on the start mark |
| Camera heading | = `mount_yaw_deg` ± 10° | Wrong mount yaw → 180° heading error → fly-away |
| Near end of markers | > 20 cm before the flight's limit | No room to fly |
| EKF vs markers | ≤ 3 cm, yaw ≤ 5° | EKF not yet converged on the vision input |
| EKF height offset | steady (spread ≤ 3 cm over 4 samples), ≤ 50 cm | EKF height origin off → reboot the Pixhawk |
| IMU vs camera tilt | roll and pitch ≤ 4° | Wrong `tilt_deg` / `mount_roll_deg` (the bracket moved) |
| Camera thread errors, unknown IDs | reported | Code/camera failure; stray markers |

The IMU-vs-camera tilt check was the tool used to re-measure the bracket angle (41.6°) after it moved during flights.

**Cross-question.** *Why must everything hold for 2 s, not once?* — A single good frame proves nothing; 2 s of agreement
shows the estimate is stable before the props spin up.

### I8. How does the drone move forward along the line? <span class="lvl b">Basic</span>

**Short answer.** The Pi streams position + velocity setpoints at 20 Hz along a minimum-jerk path in x, with z taken from the
height profile, and ArduCopter's position controller tilts the drone to follow them. It flies **tail-first** at up to
5.5 cm/s (best run), heading held constant.

**Explanation.** After take-off settles, `plan_line()` builds legs: move onto the centre line if needed, hold 3 s, the line
leg (L = 249 cm), hold 3 s. A moving leg of length L uses s(u) = 10u³ − 15u⁴ + 6u⁵ with duration T = 1.875·L / v_max
(249 cm at 5.5 cm/s → 85 s), so it starts and stops with zero velocity and acceleration (no jerk, no overshoot). Each
tick the Pi computes x(t) and v_x(t), sets z = profile(x) and v_z = profile′(x)·v_x, and sends
`SET_POSITION_TARGET_LOCAL_NED`. To move forward, ArduCopter pitches the drone a few degrees (lean ≤ 15°), producing a
horizontal thrust component. If the pose becomes stale (> 0.3 s) the path clock stops and the velocity is zeroed, so the
drone holds and resumes when markers return. The yaw is held at the take-off heading; with the camera at the tail, the drone
moves along its own −x.

**Cross-question.** *Why so slow?* — The brief does not require speed; slow flight keeps the climb rate low, motion blur
negligible and the marker count high, and gives the safety checks time to act.

### I11. How does the drone detect a box ahead, and how far ahead can it see one? <span class="lvl i">Intermediate</span>

**Short answer.** In the flown pipeline it does **not** detect boxes as obstacles: each box is a known surface in the map,
and its top markers are just more landmarks. The climb comes from the height profile, which starts rising before the frame
reaches the box. The camera sees roughly the next 40–60 cm of course; in the `flight/` pipeline that view is used to
*measure* a step ahead.

**Explanation.** Honest version for the examiner: `line_nav.py` reads the box positions and heights from
`line/markers_terrain.yaml`; the profile already contains every climb before the flight starts (printed in the plan). The
camera's job is to tell the drone *where it is* (x, y, z) relative to markers, so it knows which part of the profile
applies. The box-top markers come into view well before the box (median 5 markers in view per pose; the optical axis hits
the floor about 23 cm ahead of the lens, and markers stay usable until they are < 15 px or > 75° oblique). The 45° portrait
mount was chosen so a box-top marker is seen ≥ 37 cm before the frame reaches a 15 cm box (`docs/aruco_design.md` §4). In the
`flight/` pipeline, the camera builds a 1-D terrain map ahead of the drone and the first bin ≥ 2 cm higher than the current
surface is reported as a step (height and distance), which triggers stop-climb-go (simulator only).

**Cross-question.** *So could it avoid a box that is not in the map?* — No; a box without markers is invisible, and one with
markers but not in the map would be flown into by the profile (the "too low" check would land the drone).

### I15. Which MAVLink messages go from the Pi to the Pixhawk and back? <span class="lvl i">Intermediate</span>

**Short answer.** Pi → Pixhawk: heartbeat, EKF origin, `VISION_POSITION_ESTIMATE`, `SET_POSITION_TARGET_LOCAL_NED` and
commands (arm, take-off, set mode, message intervals). Pixhawk → Pi: heartbeat (armed, mode), attitude, local position,
landed state, motor outputs, vibration, battery, status texts.

**Explanation.**

| Direction | Message | Rate / when | Purpose |
|---|---|---|---|
| Pi → FC | `HEARTBEAT` (sysid 245, onboard controller) | 1 Hz | GCS failsafe watches it |
| Pi → FC | `SET_GPS_GLOBAL_ORIGIN` | start-up | EKF origin indoors |
| Pi → FC | `COMMAND_LONG`: `SET_MESSAGE_INTERVAL` | start-up | Request telemetry rates |
| Pi → FC | `VISION_POSITION_ESTIMATE` (µs capture time, x, y, z, roll, pitch, yaw, NED) | every pose (~30 Hz) | ExtNav for EKF3 |
| Pi → FC | `SET_POSITION_TARGET_LOCAL_NED` (pos + vel, yaw) | 20 Hz | GUIDED path |
| Pi → FC | `COMMAND_LONG`: arm, `NAV_TAKEOFF`, `DO_SET_MODE` (GUIDED/LAND) | events | Mission control |
| FC → Pi | `HEARTBEAT` | 1 Hz | Armed flag, flight mode |
| FC → Pi | `ATTITUDE`, `LOCAL_POSITION_NED` | 50 Hz | IMU roll/pitch for marker solution choice; EKF position for safety checks |
| FC → Pi | `EXTENDED_SYS_STATE`, `SERVO_OUTPUT_RAW`, `VIBRATION`, `SYS_STATUS`, `STATUSTEXT` | 2–20 Hz | Landed state, motors, vibration, battery (logged) |

Transport: USB serial, MAVLink 2 (`MAVLINK20=1`), via pymavlink in `flight/bridge.py`; one lock serialises sends from the
heartbeat thread and the control loop.

**Cross-question.** *Why does the Pi need the Pixhawk's attitude?* — To choose the upward IPPE solution and level the marker
geometry (→ A7), and for the IMU-vs-camera tilt check.

### I18. How are coordinates converted between the course frame and NED? <span class="lvl i">Intermediate</span>

**Short answer.** With F = diag(1, −1, −1): flip y and z. Positions: p_NED = F·p_course. Rotations: R_NED = F·R·F (the same
flip turns FLU body axes into FRD). Yaw changes sign. A measured height offset z_off is added to setpoints.

**Explanation.** The course frame is x forward, y left, z up; ArduPilot's local frame is NED (x "north" = course x here,
y east = right, z down) and its body frame is FRD. Rotating 180° about x maps one to the other: y → −y, z → −z, which is
F. F is its own inverse (F·F = I), so the same matrix converts both ways. For a rotation matrix describing body →
world, both sides flip: R_NED = F·R_course·F. Euler angles are then extracted ZYX from R_NED: yaw = atan2(R₁₀, R₀₀),
pitch = −asin(R₂₀), roll = atan2(R₂₁, R₂₂). In `send_target`, the setpoint is shifted by `z_off`, the constant difference
between the EKF's local height and the marker height measured during pre-flight and then frozen (the EKF origin and IMU
height can sit a few cm off), so a "15 cm" target means 15 cm in the marker frame.

**Cross-question.** *What would a sign error here do?* — Exactly the kind of fly-away the pre-flight checks guard against:
EKF vs markers must agree within 3 cm and 5° before arming.

### I19. How is the camera mount represented in the code? <span class="lvl i">Intermediate</span>

**Short answer.** As a rotation (camera axes in the drone's level body frame) built from tilt, portrait, mount roll and mount
yaw, plus an offset vector (lens position relative to the landing-gear point), all from `config/drone.yaml`
(`mono_camera`) and computed in `perception/geometry.py`.

**Explanation.** `camera_rotation(tilt)` builds the OpenCV camera axes for a camera looking forward and `tilt` below
horizontal: optical z = (cos t, 0, −sin t), image x = body right, image y = z × x. `portrait: true` turns the sensor 90°
about the optical axis (columns [y, −x, z]), so the long side runs along the course. `mount_roll_deg` (3.9°) rotates the
camera about its own look direction; `mount_yaw_deg` (180°) turns it about the vertical axis (camera at the tail). For marker
selection, the IMU roll and pitch are applied on top (`attitude_matrix`), giving the level-frame camera rotation. The offset:
`mount_yaw · (offset_ahead 0.09, 0, height 0.05)`. `rotate_180` (board upside down) is handled in the sensor by libcamera
(h + v flip) before any geometry, and the calibration records it.

**Cross-question.** *How did you measure the tilt and roll?* — With `line_nav.py --check`: the difference between the
IMU's tilt and the camera-derived tilt gives the correction (e.g. pitch diff +5.5° → tilt 55.1 → 49.6°).

### I31. How is the camera simulated in SITL, and which noise, latency and miss rate are added? <span class="lvl i">Intermediate</span>

**Short answer.** `sim/marker_camera.py` projects every mapped marker's four corners from the simulator's **true** pose
through the same camera model, keeps only markers that a real camera could detect, adds pixel noise, random misses and a
delay, and hands the corners to the normal pose code. Line demo: 0.5 px noise, 5 % misses, 50 ms latency; box-course runs:
0.3 px, 2 %, 50 ms; stress test: 1 px, 20 %, 100 ms.

**Explanation.** ArduCopter SITL publishes the true pose (`SIM_STATE`); the simulated camera uses the same geometry
(`perception/geometry.py`) and intrinsics. A marker is kept if all four corners are inside the image, it is not hidden by a
box face, it faces the camera, it is not more oblique than the limit and its side is ≥ 15 px. Gaussian noise is added to the
corners, a fraction is randomly dropped, and the result is released after the latency. From there the real code runs:
`solvePnP`, `PoseSolver`, jump filter, `VISION_POSITION_ESTIMATE`, EKF3, GUIDED. Projecting corners instead of rendering
images keeps it real-time; the image path itself (rendering + detection) is covered by unit tests. Limitation: no motion
blur, lighting, lens-calibration error, vibration or loose bracket, so SITL is optimistic (hover 0.8 cm in SITL vs 4.7 cm
mean real).

**Cross-question.** *What did SITL find that saved real flights?* — Take-off cancelled by early setpoints, the take-off
overshoot/settle problem, "Gyros inconsistent" arming refusals (SITL only), and the touch-down rule in `flight/`.

## 4.5 Real-World Scenarios

### R1. What happens if the camera loses sight of every marker? <span class="lvl b">Basic</span>

**Short answer.** After 0.3 s the path pauses and the drone holds its last setpoint; if no marker returns within 1.5 s the
script commands LAND. The EKF meanwhile dead-reckons on the IMU, and ArduPilot's own EKF failsafe would also land it.

**Explanation.** The pose age is checked every 50 ms tick. Age > `HOLD_AFTER_S` (0.3 s): the path clock stops and the
velocity feed-forward is zeroed, so the target stops moving; the other safety checks are skipped, because they would use
stale positions. Age > `LAND_AFTER_S` (1.5 s): land. Why the hold first: short gaps (a reflection, a missed frame, a box edge)
are normal, and SITL showed 30–40 cm marker gaps are harmless. Why land quickly: without markers there is no position, height
or heading input, and the IMU-only estimate drifts quadratically (in a 1 m SITL gap it drifted 9.6 cm and the estimate was up
to 32 cm off). Tested: SITL markers hidden 1 s mid-line → held, then finished; hidden 3 s → landed and disarmed. On the real
drone, the 4 Dec 00:32 hover landed with "no marker for more than 1.5 s". The script also refuses to start if markers are
lost while waiting for GUIDED. Backstop: `FS_EKF_ACTION 1` lands when the EKF loses its position.

**Cross-question.** *How does it land blind without height?* — LAND descends at `LAND_SPD_MS` 0.3 m/s on the EKF's
IMU-propagated estimate and stops when the land detector sees touchdown; from 15–50 cm this takes ~1–2 s.

### R3. What happens if a marker is misread or gives a wild pose? <span class="lvl i">Intermediate</span>

**Short answer.** Four filters stop it: per-marker quality gates, the 5 cm median outlier cut, the lone-marker jump filter, and
the EKF's innovation gate; if a bad pose still pulls the EKF away, the EKF-vs-marker check lands the drone.

**Explanation.**
1. **Per marker:** IDs not in the map are ignored; markers < 15 px, > 75° oblique, or with no upward-facing IPPE solution are
   rejected (this removes most flipped poses).
2. **Across markers:** each marker gives a full drone pose; those > 5 cm from the median are dropped.
3. **Over time:** a pose resting on one marker that jumps > 12 cm from the last accepted pose within 0.5 s is dropped
   (drone speed ≤ 15 cm/s). Origin: the 12:35 flight on 4 Dec, where one frame put the drone at (162, −36) cm instead of
   (107, −4) and the EKF jump landed it. After 0.5 s without an accepted pose, the next pose is accepted unconditionally, so
   a bad reference cannot lock out good poses.
4. **EKF:** measurements with too large an innovation are rejected; `VISO_POS_M_NSE` (5 cm) limits how much one frame moves
   the estimate.
5. **Last resort:** EKF and markers > 25 cm apart for 0.5 s → land.

**Cross-question.** *Why not reject every single-marker pose?* — 6 % of poses rest on one marker; rejecting them all would
create gaps and hold events. The jump filter rejects only the implausible ones.

### R5. What happens if the Pi crashes or its cable to the Pixhawk comes loose mid-flight? <span class="lvl i">Intermediate</span>

**Short answer.** The Pixhawk handles it alone: setpoints stop → after 0.5 s GUIDED holds (`GUID_TIMEOUT`); vision stops →
the EKF loses position (`FS_EKF_ACTION 1` → land); the Pi's heartbeat stops → after 2 s the GCS failsafe lands
(`FS_GCS_ENABLE 5`, `FS_GCS_TIMEOUT 2`). The pilot can switch to Stabilize at any time.

**Explanation.** The design principle: the Pi is not trusted to be alive, so every Pi-dependent input has an autopilot-side
timeout. The Pi sends a heartbeat as system ID 245, registered as the GCS (`MAV_GCS_SYSID 245`), from its own thread; if
the program dies or the link breaks, the heartbeats stop and ArduCopter lands. `FS_OPTIONS 16` makes the GCS failsafe ignore
pilot-controlled modes, so after a takeover in Stabilize the pilot is not interrupted. A crash inside only the camera thread
is caught: the error is stored, no poses come out, and the flight script lands after 1.5 s. A failure of the live-preview
thread is swallowed ("the picture must never stop the flight"). Not formally tested on hardware: `docs/test_plan.md` T11
(Pi killed, TX off) is not recorded as run. <span class="verify">⚠ Verify if you performed these tests.</span>

**Cross-question.** *Why land and not hold?* — Without the Pi there is no vision, so no position or height; holding would drift.

### R8. What happens if the drone drifts sideways off the line? <span class="lvl i">Intermediate</span>

**Short answer.** The markers measure y every frame, the EKF has it, and ArduCopter's position loop pulls the drone back to
y = 0 (the setpoint is always on the centre line). If it is ever more than 25 cm off the line, the script lands.

**Explanation.** The target y is 0 on every leg; the first leg moves the drone onto the centre line if it took off more than
1 cm off it, and the pre-flight check requires |y| ≤ 8 cm on the start mark. Sideways errors come from imbalance, CG offset,
prop wash and the position-loop tuning. Logs of 4 Dec showed a slow sideways swing of about ±10 cm with a 4–7 s period: the
velocity loop's I-term overshooting with too little damping. Halving `PSC_NE_VEL_I` to 0.5 and doubling `PSC_NE_VEL_D` to 0.5
reduced it; in the best run y was 4.6 cm RMS (max 16 cm). Pitch/roll trims (`AHRS_TRIM_X/Y`) stopped a 12 cm slide at
lift-off. The camera's wide portrait view keeps markers visible even 15 cm to the side, and markers sit on a 12 cm strip, so
y errors up to 25 cm still leave markers in view. `OFF_LINE_M` = 25 cm and `OFF_TARGET_M` = 25 cm land the drone beyond that.

**Cross-question.** *Why 25 cm?* — Beyond that the frame may leave the boxes (12–30 cm wide) and markers start leaving the view;
it is also far outside normal behaviour (max 16 cm in the best run).

### R10. What happens if the EKF position and the marker position disagree? <span class="lvl i">Intermediate</span>

**Short answer.** Before take-off, the drone will not arm unless they agree within 3 cm and 5°. In flight, if they differ by
more than 25 cm for 0.5 s, the script lands, because one of the two is wrong and we cannot tell which.

**Explanation.** Normally the EKF follows the markers within about 1 cm (1.1 cm mean in the best run). Disagreement means
(a) the EKF rejected the vision input (innovation gate) after a jump, (b) the IMU data is corrupted (vibration/clipping
makes the EKF's height sink: → R13), (c) a timing error (wrong `VISO_DELAY_MS`), or (d) a genuinely bad vision pose. The
rule was first "15 cm, at once": a single bad frame landed three flights on 4 Dec (12:04, 12:17, 12:35). It became 25 cm
for 0.5 s, so a short disagreement can close again, while a real divergence still lands within half a second. The check is
skipped while the pose is stale (> 0.3 s), because then the comparison is meaningless. The EKF height offset `z_off`
(measured on the ground) is removed first.

**Cross-question.** *Which one do you trust while landing?* — ArduCopter's LAND uses the EKF; the point of landing is to end the
flight before the divergence grows.

### R13. What caused the runaway climbs at take-off on 5 Dec, and how did vibration corrupt the EKF height? <span class="lvl a">Advanced</span>

**Short answer.** High vibration with accelerometer **clipping** during the high-throttle take-off made the EKF believe the
drone was sinking; the height controller added throttle, so the drone actually climbed (camera height 23 → 80 cm) while the
EKF height *fell* (23 → 20 cm). Our EKF-vs-markers check caught the 25 cm disagreement and landed it.

**Explanation.** Flights 05:10 and 05:12 on 5 Dec: vibration Z mean ~26 m/s² with peaks 56–60, the clip counter rose by
45–70 within a second, motors went to 1800–1900 µs. When an accelerometer saturates, the measured acceleration is cut off
asymmetrically, so the integrated vertical velocity is biased downward. The EKF trusts the IMU in the short term and,
with vision noise at 5 cm, cannot pull the estimate back quickly enough; the innovation gate may even start rejecting the
camera. The height loop sees "too low" and climbs harder: positive feedback. Likely root cause: prop or motor damage after
a hard drop at 03:51, plus few markers in view during take-off (~3.2 vs 5.1 in a good hover), plus ground effect at high
throttle. A 30 s hover at 05:28 with vibration Z 17 (max 21) and no clipping worked perfectly (2.1 cm from the point).
Fix: replace/balance props, check motor mounts, soft-mount the Pixhawk, enable the harmonic notch filter.

**Cross-question.** *Why not land on vibration directly?* — ArduPilot has `FS_VIBE_ENABLE 1` (it switches to a
vibration-resistant height estimate); our 25 cm EKF-vs-vision check is the explicit guard.

### R18. How do we deal with the ±3–4 cm frame-to-frame camera height jitter in prop wash? <span class="lvl i">Intermediate</span>

**Short answer.** We never react to single frames: the median over several markers, EKF smoothing (`VISO_POS_M_NSE 0.05`), a
1 s mean for the take-off settle check, and time-debounced safety checks (0.3 s too-low, 0.5 s too-high and EKF-diff).

**Explanation.** Jitter sources: prop-wash vibration of the camera, motion between corner detections, and the geometry of
small far markers (error ∝ Z²); frames with only 2–3 markers jumped 5–12 cm. Measures: (1) the median of 4–6 markers
cancels independent marker errors; (2) EKF3 blends the vision with the IMU; the noise setting decides how much one frame
moves the estimate (0.03 followed the noise, 0.08 lagged and bounced, 0.05 worked); (3) the take-off is "settled" when the
1 s **mean** is within 3 cm and no frame is 7 cm off: requiring every frame within 3 cm never passed on the real drone;
(4) safety rules require the condition to persist (`LOW_FOR_S` 0.3 s, `HIGH_FOR_S` 0.5 s, `EKF_DIFF_FOR_S` 0.5 s); each
was changed from "one frame" after single frames landed real flights.

**Cross-question.** *Why not filter heavily on the Pi?* — Extra filtering adds latency to the EKF input; the EKF already
fuses with the IMU, which is the right place to smooth.

### R24. How do we handle positional drift, and why does the position not drift while markers are in view? <span class="lvl i">Intermediate</span>

**Short answer.** Each frame measures the position **absolutely** against fixed, surveyed markers, so errors do not add up
over time; the error stays bounded by the pose noise and the map accuracy (≈ 1–3 cm). Drift only appears when no marker is
visible, and we limit that to 1.5 s before landing.

**Explanation.** Drift happens when a position is obtained by *integrating* something: IMU acceleration (error grows ∝ t²),
optical flow or wheel odometry (∝ t), visual odometry (frame-to-frame). Our pose is not integrated: frame k's position comes
from the markers seen in frame k, independent of frame k−1. The heading too comes from the markers' arrows (no compass
drift, no gyro integration drift). The EKF uses the IMU only to bridge between frames and short gaps. What remains: map
survey errors (±1 cm in x, ±2–3 cm in y), which appear as a small fixed offset or a jump when the set of visible markers
changes, not as drift; and IMU dead reckoning during marker loss, limited by the 0.3 s hold / 1.5 s land rules. SITL
quantified it: a 1 m gap in the markers gave 9.6 cm drift and a 32 cm estimate error, which is why gaps must be shorter
than the camera's view.

**Working.** IMU dead reckoning with accelerometer bias b: position error ≈ ½·b·t²; with b = 0.1 m/s², 1.5 s → 11 cm.

**Cross-question.** *Then why did the real drone swing ±10 cm?* — That is control error (position-loop tuning), not estimate
drift: the markers measured the swing correctly.



## 4.6 Limitations and Improvements

### L1. What are the main limitations of our current implementation? <span class="lvl b">Basic</span>

**Short answer.** Markers are required everywhere; box heights in the flown pipeline come from the map; no detection of
unmarked obstacles; straight-line course only; real-drone accuracy limited by hardware (vibration, imbalance, loose
bracket, battery sag) and an interim calibration; no independent ground truth for the real clearance error.

**Explanation.**

| Area | Limitation |
|---|---|
| Sensing | No marker → no position, height or heading; surfaces without markers are invisible; markers must stay flat |
| Terrain | Flown pipeline uses the map's box heights (vision-measured terrain only in SITL, `flight/`) |
| Geometry | Terrain treated as 1-D along a straight line; no turns; the map must be surveyed (±1–3 cm) |
| Calibration | RMS 1.05 px, image centre only (interim) |
| Hardware | Bracket moved ~6° per flight; CCW/CW yaw imbalance; forward CG; vibration; battery sag; battery failsafe off at the best run |
| Control | Takeover only by mode switch; 15 cm (not 10 cm) because of height wobble |
| Evidence | One complete real terrain run; tracking error measured by the same camera; ramps not flown in the best run; 5 unit tests failing on live config |

**Cross-question.** *Which would you fix first?* — The mechanics (rigid bracket, balanced props, CG, vibration damping), because
every software result depends on a steady hover.

### L2. Is terrain estimation in the flown pipeline truly vision-based, when the box heights come from the map file? <span class="lvl i">Intermediate</span>

**Short answer.** Partly. Vision measures the drone's height and position relative to the markers; the box *heights* are
entered in the map (`terrain:` list and each marker's z), so the terrain itself is not re-estimated in flight. The fully
vision-measured terrain exists in our `flight/` pipeline, but it was verified only in SITL.

**Explanation.** In `line_nav.py`, clearance = z_vision − Terrain.under(x), where under() reads the map. The camera *does*
measure the geometry continuously: every marker gives the camera's height above that marker's plane, and a wrong map height
would show up as a disagreement between markers on different surfaces and in the pre-flight height check on the start
stand. But the planned climbs come from typed values (e.g. 6, 12, 27, 35 cm, later re-measured as 28.5). Our own
specification says a pre-loaded height map would "turn vision-based terrain estimation into a lookup table", and the
`flight/` pipeline was built for exactly that reason: tile points measured by the camera build a registered 1-D terrain map
(clearance error RMS ≈ 33 mm in 12 SITL flights). We moved to `line_nav.py` for the real flights because it was the code
proven on hardware before the deadline. The honest improvement is to feed the camera-measured surface heights from
`clearance_sources/aruco.py` into the profile, or to verify the map's heights with the camera before flight.

**Cross-question.** *Did the camera ever disagree with the map?* — Yes: on the start stand the camera consistently read 19.7–22 cm
where the tape said 23 cm, so the map value was changed to 20 cm; box heights were revised from 25/32 to 27/35 and later 28.5.

### L3. Why can't our drone detect an unmarked obstacle in front of it, and how would you add that? <span class="lvl i">Intermediate</span>

**Short answer.** Our only perception is marker detection; a surface without markers produces no measurement, so it is
invisible. To add obstacle detection we would need a dense depth sensor or stereo looking forward, or image-based detection
of box faces.

**Explanation.** ArUco detection finds specific black-and-white patterns; a plain cardboard face, a person or a wall gives no
detections at all. In the flown pipeline even a *marked* box is not "detected": its presence comes from the map, so the
profile would not climb for an unmapped box; only the too-low check (gear within 4 cm of the mapped surface) and the pilot
protect against it. Options: (1) **stereo depth** (we built SGBM + IR projector in SITL; it sees vertical faces and plain
cardboard); (2) a **depth camera** (RealSense/OAK-D) facing forward-down; (3) a **forward ToF/LiDAR** for obstacle detection:
the brief forbids only a *downward* ranging sensor as the primary terrain distance, so a forward sensor used for collision
avoidance is arguably allowed; (4) **image segmentation** of box faces with a CNN; (5) at minimum, use the `flight/` terrain
map, which measures step heights from the markers in view and stops before an unexpected up-step.

**Cross-question.** *What would you do on detecting an obstacle?* — Stop (hold position), measure its top height, then either
climb to top + clearance (stop-climb-go) or land if it is too tall.

## 4.7 Advanced and Cross-Questions

### X2. Why feed the vision height into the EKF (`EK3_SRC1_POSZ 6`) instead of using the barometer? <span class="lvl a">Advanced</span>

**Short answer.** The barometer is far too inaccurate at our scale indoors (±0.5 m swings, drift up to +2.4 m in prop wash),
while the marker height is absolute and centimetre-accurate at ~30 Hz. With the vision height inside the EKF, ArduCopter's
own altitude controller flies the clearance profile directly.

**Explanation.** Barometers resolve about 10 cm in still air; propeller wash, ground effect (a pressure rise near the floor)
and doors opening change the reading by tens of cm. The `flight/` design kept the baro as EKF height and corrected its drift
on the Pi (disturbance observer cancelling a vertical-velocity bias of several cm/s), which is complex. The line demo makes
the camera the EKF height source: then the EKF's z *is* the vision height, smoothed with the IMU, and a z setpoint of
"surface + 15 cm" means exactly that. Costs: (1) no markers → no height, so hold/land quickly; (2) vision noise and lag
enter the height loop (the `VISO_POS_M_NSE` trade-off; 0.08 made the height bounce); (3) the EKF height can sit a constant
offset from the marker height, so the Pi measures `z_off` before take-off and corrects setpoints. In PX4 SITL an analogous
"range as height" configuration ran away by ±1.5 m over boxes, because a downward range jumps at every box edge; our
marker height does not jump at edges because it is referenced to the floor frame.

**Cross-question.** *Why does a rangefinder jump at box edges but our vision height doesn't?* — A rangefinder measures distance
to the surface below (changes at each edge); our z is the drone's height in the course frame, computed from markers at known
heights, so it is continuous.

### X4. Isn't a pre-loaded box-height list just a lookup table? Defend your approach. <span class="lvl a">Advanced</span>

**Short answer.** Partly yes, and we should say so: in the flown pipeline the *terrain heights* are a prior from the map,
while *everything about the drone* (its height, position and heading relative to the terrain) is measured by vision every
frame. We also built and validated in SITL the version where the camera measures the surface heights.

**Explanation.** Be honest first, then defend. Defence points: (1) the clearance requires knowing the drone's height *above
the actual surface*, and that measurement (z from the markers) is vision-only: no barometer, no rangefinder; (2) the map
holds landmark positions, just as visual-localisation systems use a map of known features; the brief requires vision as the
primary terrain-*distance* sensor, and the distance to the surfaces is measured by the camera; (3) the vision checks the map:
the pre-flight check refuses to fly if the measured height on the start surface differs from the map by 3 cm, and that is how
we discovered the stand was 20, not 23 cm; (4) the vision-measured alternative (`flight/`: tile points → registered 1-D map
→ Kalman filter → PID with step detection) exists and flew 12/12 SITL courses with no floor violations. Admit the trade-off:
we chose the map-based profile for the real flights because it was robust and finished before the deadline, and the next
step is to feed the measured terrain into it.

**Cross-question.** *What would break if someone moved a box?* — The profile would be wrong. The pose would still be right
(markers move with the box, but their map positions would be wrong, so poses from those markers would disagree and be
outvoted by the median); the too-low check would land the drone if the frame got within 4 cm of a surface.

### X5. If ArUco gives an absolute pose every frame, why do we still need an EKF? <span class="lvl a">Advanced</span>

**Short answer.** Because the vision pose is slow (~30 Hz), delayed (~40–60 ms), noisy (±1–4 cm) and sometimes missing,
while the control loops need a smooth, current position **and velocity** at 400 Hz. The EKF fuses vision with the IMU to
provide that, and ArduCopter's controllers only accept the EKF's output.

**Explanation.** (1) **Rate:** the IMU predicts motion between camera frames. (2) **Delay:** the EKF runs on a delayed time
horizon and fuses each measurement at its capture time (`VISO_DELAY_MS` 60), then propagates to the present with the IMU;
using the raw pose would mean controlling with 40–60 ms old data. (3) **Velocity:** the velocity loop needs velocity;
differentiating a noisy 30 Hz position would amplify noise; the EKF estimates velocity consistently with the accelerometers.
(4) **Noise:** it weighs each measurement by its stated noise, smoothing jitter. (5) **Gaps:** it dead-reckons through
dropouts (we allow up to 1.5 s). (6) **Outliers:** the innovation gate rejects inconsistent poses. (7) **Attitude:**
roll/pitch come from the IMU via the EKF, much better than vision. The cost: one more tuning parameter (noise) and a
possible EKF-vs-vision divergence, which we monitor (→ R10).

**Cross-question.** *What happens if VISO_DELAY_MS is wrong?* — The EKF compares the measurement with the wrong past state;
during motion this looks like a position error, causing oscillation or rejected measurements. We measured the pose age
(median 38 ms, p95 54 ms) and used 60 ms.

### X8. What is the computational complexity of ArUco detection and pose solving per frame? <span class="lvl a">Advanced</span>

**Short answer.** Detection is O(N) in the number of pixels (thresholding and contour tracing dominate), plus O(C·D) for
matching C candidates against D dictionary words; pose solving is O(1) per marker (closed-form IPPE on 4 points) and the
fusion is O(M log M) for M markers. In practice ≈ 13 ms per 960×600 frame on the Pi 4.

**Explanation.** Adaptive thresholding over a few window sizes is O(N·w) with box filters (integral images make it O(N));
contour finding is O(N); polygon approximation is linear in contour length. Each candidate quad is warped (fixed cell grid,
O(1)) and its 16 bits compared with 50 words × 4 rotations (O(D)). Sub-pixel refinement is O(window) per corner. IPPE solves a
homography and a closed-form pose: constant time. The median over M ≈ 5 positions and a 3×3 SVD are negligible. So the
cost scales with image area: that is why we process at 960×600 (640 px gave 7.7 mm median error in simulation, 960 px gave
5.1 mm, at 13 ms per frame on the Pi 4) instead of full 1280×800. The camera, not the CPU, sets the 30 fps limit; the
height profile (O(N_grid) two-sweep dilation on a 5 mm grid) is computed once before flight.

**Cross-question.** *How would you speed it up?* — Region-of-interest search around last frame's markers, lower resolution for
far markers, or a Pi 5 / NEON-optimised OpenCV.

### X9. What is the total latency from capture to motor response, and where does it come from? <span class="lvl a">Advanced</span>

**Short answer.** About 40–60 ms from the moment an image is exposed until the pose reaches the Pixhawk (38 ms median, 54 ms
p95 measured), which the EKF compensates with `VISO_DELAY_MS 60`; plus up to 50 ms for the 20 Hz setpoint loop; plus the
vehicle's own response (vertical τ ≈ 0.35 s), which dominates.

**Explanation.**

| Stage | Time |
|---|---|
| Exposure (fixed) | 1.5–3 ms |
| Sensor readout, ISP, buffer to Python | ~10–25 ms (frame-dependent) |
| Detection + pose + fusion on the Pi | ~13–20 ms |
| USB MAVLink transfer | < 1 ms |
| → Pose age at use (12:22 log) | **38 ms median, 54 ms p95** |
| EKF delayed-horizon fusion | compensated (60 ms) |
| Setpoint update period | 0–50 ms |
| Autopilot loops | 2.5 ms (400 Hz) |
| Vehicle vertical response | first-order τ ≈ 0.35 s |

Sensing latency is small compared with the dynamics, which is why the profile plans climbs in advance instead of reacting.
The pose is timestamped at capture (`time.monotonic()` right after `capture_array`) and sent in µs, so the EKF knows its age.

**Cross-question.** *How did you choose 60 ms?* — Initial estimate 40–80 ms; the logs showed 38 ms median, 54 ms p95. 60 ms is
slightly above typical (the timestamp is taken after the buffer arrives, so true exposure is a bit earlier).

### X10. How does latency limit the maximum speed and the minimum clearance? <span class="lvl a">Advanced</span>

**Short answer.** Horizontally latency is harmless at our speed (5.5 cm/s × 0.1 s ≈ 5 mm). Vertically, latency plus the
autopilot's lag lets disturbances push the drone further before the loop reacts; robustness sweeps showed 10 cm mode fails
at 0.3 s latency, and this, not sensor accuracy, sets the lowest safe clearance.

**Explanation.** The vertical error during a disturbance grows like (disturbance rate) × (latency + response time). With a
vertical bias of a few cm/s and ~0.35 s response plus ~0.1 s sensing, excursions of 2–4 cm are expected, matching the
real height wobble (σ ≈ 1.6–2 cm in good flights). A clearance target must exceed that wobble plus the too-low threshold
(4 cm) plus margin: hence 15 cm on the real drone. For speed: the profile's climb slope is climb rate / speed; faster flight
means starting climbs earlier; if latency grows, the actual climb lags the plan by (latency × climb rate), which the 5 cm edge
margin absorbs. From `reports/robustness.md`: 10 cm mode kept ≥ 1.8 cm margin up to 0.2 s latency, 1.5 cm noise, 7.5 Hz rate
and 8 cm/s bias, failing at 0.3 s latency or 12 cm/s bias; 20 cm mode kept ≥ 3.4 cm.

**Working.** Horizontal lag error = v·L = 0.055 × 0.1 ≈ 5.5 mm. Motion blur = v·t_exp = 0.055 × 0.003 ≈ 0.2 mm.

**Cross-question.** *What would let you fly faster?* — Higher climb rate limit, earlier sensing of steps, lower latency, and a
better-damped vertical loop.

### X11. Why does monocular marker depth error grow with distance, and why do near markers matter most? <span class="lvl a">Advanced</span>

**Short answer.** Depth comes from the marker's apparent size s = f·S/Z; a fixed pixel error δs changes Z by
δZ = (Z²/(f·S))·δs, so the error grows with the **square** of the distance. Near markers are larger in the image and much
more accurate.

**Explanation.** Differentiating Z = f·S/s gives |dZ/ds| = Z/s = Z²/(f·S). With f ≈ 511 px and S = 0.076 m:
1 px of size error → 2.3 mm at 30 cm, 6.4 mm at 50 cm, 16 mm at 80 cm. Far markers are also more oblique (worse corner
localisation, more planar ambiguity) and nearer the image edge (where our calibration is weakest). That is why we reject
markers below 15 px and above 75° obliquity, and why the median over many markers helps. A better fusion would weight each
marker by 1/Z⁴ (inverse variance) or solve one PnP with all corners. The marker size and the camera's tilt choose the
trade-off: bigger markers → more accurate but fewer in view.

![Depth error versus distance for our camera and marker](viva_figures/f5_depth_error.png)

**Cross-question.** *Does a wrong mount tilt cause height error?* — Barely: the camera position comes from the marker; the tilt
only rotates the 10 cm lens-to-gear offset, so a 6° error moves the gear point by about 0.10 × 0.105 ≈ 1 cm.

### X15. How would you redesign the system if markers were not allowed? <span class="lvl a">Advanced</span>

**Short answer.** Split the two jobs markers do: use **optical flow** (the MTF-01) for horizontal position (allowed for state
estimation), and **stereo or a depth camera** looking forward-down for the terrain, feeding our existing `flight/` 1-D
terrain map, Kalman filter and stop-climb-go controller.

**Explanation.** Without markers: (1) **Position:** MTF-01 flow + its ToF scale → `EK3_SRC1_VELXY 5`; heading from the gyro
(yaw drift slow over a 3 m flight) or a calibrated compass. (2) **Terrain/clearance:** stereo SGBM with an IR dot projector on
plain cardboard (we built and validated this in SITL: min true clearance 7.6/12.8/17.8 cm at 10/15/20 cm) or an OAK-D/RealSense
with on-board depth. The depth points go into `perception/terrain.py` (registered 1-D map, 95th percentile per bin, RANSAC
planes for slopes) and `perception/filter.py`. (3) **Height:** vision-registered height (visual odometry in z) with the baro
only as fallback, as `flight/` already does. (4) **Control:** the `flight/` PID + disturbance observer + step detection, which
reacts to *measured* terrain and handles unmarked boxes. (5) **Compute:** Pi 5 or Jetson for stereo at ≥ 10 Hz. This
satisfies the brief's vision-primary rule (the ToF of the flow sensor only scales flow, it does not measure clearance).

**Cross-question.** *What is the hardest part of that design?* — Plain cardboard has little texture for stereo; the IR projector
solves it, but sunlight washes the dots out.

## 4.8 Mathematical and Theoretical Questions

### M2. How does a known marker size give depth (Z = f·S/s), and what is f in pixels? <span class="lvl i">Intermediate</span>

**Short answer.** By similar triangles in the pinhole model, an object of real size S at distance Z appears s = f·S/Z pixels
long, so Z = f·S/s. f is the focal length expressed in pixels (from calibration): ≈ 511 px at our 960 px working width.

**Explanation.** The pinhole projection is u = f·X/Z + c_x, v = f·Y/Z + c_y. Two corners S apart at depth Z project
f·S/Z pixels apart. f_px = f_mm / pixel pitch; calibration estimates it directly: fx = 681.8 px at 1280 px width, scaled by
960/1280 = 0.75 → 511 px. Example: S = 0.076 m, Z = 0.30 m → s = 511 × 0.076 / 0.30 ≈ 129 px. In practice we do not use
this formula alone: IPPE uses all four corners (a full homography), so it also recovers the tilt, and Z then means the
distance along the optical axis; the height above the marker plane is the component of the camera position along the marker
normal (`plane_distance()` = |n·t|). The formula is the intuition for why scale is observable with one camera.

**Working.** Z = f·S/s ⇒ s = 511 × 0.076 / 0.30 = 129 px; at 0.5 m, 78 px; the 15 px minimum ⇒ Z ≤ 2.6 m.

**Cross-question.** *Why is f different for x and y (681.8 vs 642.8)?* — Non-square effective pixels and the strong distortion
model trading off with focal length in an interim calibration; ideally they are nearly equal.

### M3. Work out how a 1 px corner error turns into depth error at 30 cm with our camera. <span class="lvl i">Intermediate</span>

**Short answer.** δZ = Z²·δs/(f·S) = 0.30² × 1 / (511 × 0.076) ≈ **2.3 mm** for a 1 px error in the marker's apparent size.
Averaged over 4 sub-pixel corners and ~5 markers it drops to around a millimetre; the larger real errors come from
calibration, the map and vibration.

**Explanation.** From Z = f·S/s: dZ/ds = −f·S/s² = −Z²/(f·S). At Z = 0.30 m: f·S = 38.9 px·m, so 0.09/38.9 = 2.3 mm per
pixel. A corner error δ moves the side length by up to ~δ√2, but four corners and least-squares fitting average it; sub-pixel
refinement gives ~0.1–0.3 px noise in good light. The median of ~5 markers reduces random error further (√5 ≈ 2.2×).
Comparison of error sources at 30 cm:

| Source | Size |
|---|---|
| 1 px corner/size error | 2.3 mm |
| 2 % focal-length error (calibration) | 6 mm |
| Marker size off by 1 mm (76 vs 77 mm) | 4 mm |
| Map survey error | 10–30 mm (x, y) |
| Frame-to-frame jitter seen in flight | 30–40 mm |

So pixel noise is not the limiting factor; geometry, calibration and vibration are.

**Cross-question.** *At what distance does 1 px cost 1 cm?* — Z = √(0.01 × 38.9) ≈ 0.62 m.

### M7. Derive the camera position from one marker: p_cam = p_marker + R_cm(−Rᵀt). <span class="lvl i">Intermediate</span>

**Short answer.** PnP gives X_cam = R·X_marker + t. The camera centre is the point with X_cam = 0, so in marker coordinates it
is X_marker = −Rᵀt. Rotating that into the course frame with the marker's orientation R_cm and adding the marker's position
gives p_cam = p_m + R_cm(−Rᵀt).

**Explanation.**

```eq
1.  X_c = R · X_m + t                 (PnP: marker frame → camera frame)
2.  camera centre: X_c = 0  ⇒  0 = R · X_m + t  ⇒  X_m = −R⁻¹ t = −Rᵀ t     (R orthonormal, R⁻¹ = Rᵀ)
3.  marker frame → course frame:  X_course = p_m + R_cm · X_m
4.  ⇒  p_cam = p_m + R_cm · (−Rᵀ t)
5.  orientation: camera → marker is Rᵀ, marker → course is R_cm  ⇒  R_course_cam = R_cm · Rᵀ
```

For a flat marker with its arrow along the course, R_cm has columns (marker x → course −y, marker y → course +x,
marker z → up): R_cm = [[0, 1, 0], [−1, 0, 0], [0, 0, 1]]. On a ramp of slope θ, the y and z columns tilt by θ. The
z component of p_cam is the camera's height above the floor (marker z + height above the marker plane); the drone's gear point
then follows by subtracting the rotated mount offset: p_gear = p_cam − R_course_body·o_body.

**Cross-question.** *Why Rᵀ and not R⁻¹?* — For a rotation matrix they are equal (orthonormal), and the transpose is cheaper and
numerically exact.

### M24. How is clearance error computed for evaluation (RMSE, minimum clearance, p99 optimistic error)? <span class="lvl i">Intermediate</span>

**Short answer.** RMSE = √(mean of (clearance − setpoint)²) measures tracking; the minimum true clearance measures safety; the
p99 optimistic error (99th percentile of estimated − true clearance) measures how much the estimate overstates the room
available, which is the dangerous direction.

**Explanation.** In SITL the truth is known, so for each sample: tracking error e = c_true − c_set; estimate error
ε = c_est − c_true. Reported: RMSE of e (includes the deliberate early climbs, so it is larger than the estimate error),
min c_true (must stay above the failsafe floor = half the setpoint), RMS of ε and its 99th percentile when positive.
SITL results (`flight/`, 12 flights): RMSE vs setpoint 4.4–7.7 cm; min true clearance 7.1 cm (10 cm mode), 12.1 cm (15 cm),
15.8 cm (20 cm); estimate error RMS ≈ 33 mm; optimistic p99 9–15 mm. On the real drone there is no independent truth: from
the Pi log of the 12:22 run we computed height tracking vs the commanded setpoint (1.6 cm RMS), vs the profile at the measured
x (2.4 cm RMS, p95 4.4 cm), and the footprint clearance (min 10.3 cm, p5 12.7 cm), all *measured by the camera itself*.

**Working.** RMSE = √( (1/N) Σ (c_i − c*)² );  p99_opt = percentile₉₉( max(0, ĉ_i − c_i) ).

**Cross-question.** *How would you get real ground truth?* — Side-view video against a scale, a tape-checked reference at hover
points, or motion capture; the TF-Luna was considered but was too coarse (±6 cm, min 20 cm).

## 4.9 Testing, Simulation and Results

### T1. How did we test the system before the real flights? <span class="lvl b">Basic</span>

**Short answer.** In layers: unit tests (pytest), closed-loop tests on a fast Python vehicle model, ArduCopter 4.7.3 SITL with
the real parameters and a simulated marker camera, bench checks on the real drone with the battery unplugged
(`line_nav.py --check`), then hover → line → terrain flights.

**Explanation.** Unit tests cover geometry, ArUco detection on rendered images, the Kalman filter, the terrain map, the profile,
MAVLink frame conversions and the mission state machine. The Python vehicle model allowed thousands of quick runs for controller
robustness sweeps. SITL ran the real ArduCopter firmware (Docker), so EKF3, GUIDED behaviour and failsafes were exercised exactly;
the simulated camera made the full vision code run. On the bench (props on, battery unplugged), `--check` verified z ≈ stand height,
lifting by hand to 15 cm read ~15, sliding 5 cm left read y ≈ +5, and the IMU-vs-camera tilt matched. Pixhawk parameters were
backed up before each change (`tools/param_backups/`).

**Cross-question.** *Why test with props on?* — Our team's rule (props stay mounted); the battery is unplugged for all bench work
instead.

### T2. What were the SITL results for the hover and the 2 m line? <span class="lvl i">Intermediate</span>

**Short answer.** Hover 15 s at 15 cm: 0.8 cm mean, 2.2 cm worst from the setpoint. 2 m line at 5 cm/s: 0.7 cm mean, 1.8 cm
worst. Markers hidden 1 s: held and finished; hidden 3 s: landed and disarmed.

**Explanation.** Same `line_nav.py`, same parameter file, ArduCopter 4.7.3 SITL, simulated camera with 0.5 px noise, 5 %
misses, 50 ms latency. These numbers show the software chain (pose → EKF → GUIDED) is consistent and that the failsafes act as
designed. They are optimistic: the simulated camera has no blur, calibration error or vibration and the simulated vehicle has
no imbalance. Real hover was about 5× worse (4.7 cm mean), mostly from hardware.

**Cross-question.** *What did the 3 s blind test prove?* — That the 1.5 s land rule triggers and ArduCopter can land on IMU-only
estimates without a fly-away.

### T3. What were the SITL results on the box course (12 flights) and in the stress tests? <span class="lvl i">Intermediate</span>

**Short answer.** `flight/` pipeline, 2 courses × 3 modes × 2 seeds: 12/12 completed, no floor violations, no vision-lost hovers;
min true clearance 15.8 / 12.1 / 7.1 cm in 20 / 15 / 10 cm mode; position RMS 7–10 mm. Stress: harsh camera (1 px, 20 %
misses, 100 ms) and 30–40 cm marker gaps passed; a 1 m gap ended in a blind landing.

**Explanation.**

| Mode | Done | RMSE vs setpoint | Min true clearance | Floor | Position RMS / max |
|---|---|---|---|---|---|
| 20 cm | 4/4 | 6.6 cm | 15.8 cm | 10 cm | 9.9 / 20.5 mm |
| 15 cm | 4/4 | 5.9 cm | 12.1 cm | 7.5 cm | 8.2 / 16.1 mm |
| 10 cm | 4/4 | 5.5 cm | 7.1 cm | 5 cm | 7.0 / 14.0 mm |

RMSE includes the deliberate early climbs. With motion capture instead of markers for position, clearance results were identical
(RMSE 6.0 cm both) and position better (5.1 vs 8.4 mm). Stress (10 cm mode): harsh camera 2/2, min 6.7 cm; no markers at
2.3–2.7 m or 3.7–4.0 m: 2/2, min 7.1–7.3 cm; no markers for 1 m: hovered then landed blind (9.6 cm drift, estimate up to 32 cm off).

**Cross-question.** *What does the 1 m gap result tell you about the real course?* — Markers must cover every surface; any gap
longer than the camera's view ends the flight.

### T4. What did the real hover and out-and-back flights achieve? <span class="lvl i">Intermediate</span>

**Short answer.** 4 Dec: 10 s hover at 15 cm completed: 4.7 cm mean / 10.9 cm max from the setpoint, height RMS 1.7 cm; a 45 cm
out-and-back at 20 cm completed in 67 s: 5.3 cm mean / 16.4 cm max, height RMS 2.0 cm. 5 Dec: 30 s hover, 2.1 cm from the point
at the end.

**Explanation.** Earlier attempts landed by the safety rules: "no marker for 1.5 s" (one marker in view, pose age 332 ms) and "EKF
and markers disagree" (old 15 cm instant rule). The errors were mainly a sideways swing (y about ±10 cm, period 4–7 s) and
height jitter of a few cm, analysed from the Pixhawk logs and fixed with velocity-loop gains, trims and voltage compensation.
These flights validated hover and straight-line motion on hardware before the terrain run.

**Cross-question.** *Why worse than SITL?* — Real vibration, motor imbalance, loose bracket, battery sag, interim calibration,
and lighting, none of which SITL models.

### T5. What were the numbers for our best real terrain run (4 Dec, 12:22)? <span class="lvl i">Intermediate</span>

**Short answer.** 249 cm path in 85 s at 5.5 cm/s over the 6 / 12 / 27 / 35 cm boxes to the floor; start/end held within
1.4 / 1.3 cm; height 1.6 cm RMS from the commanded setpoint; sideways 4.6 cm RMS; lowest footprint clearance 10.3 cm vs 15 cm
planned; automatic landing, no safety landing.

**Explanation.** Computed from `line/logs/pi/line_20261204_122242.csv` (line leg, 1632 samples at ~19 Hz):

| Metric | Value |
|---|---|
| Height vs commanded setpoint | 1.6 cm RMS, max 11.7 cm |
| Height vs profile at measured x | 2.4 cm RMS, p95 4.4 cm |
| Sideways (y) | 4.6 cm RMS, max 16.4 cm |
| Footprint clearance | min 10.3 cm, 5th percentile 12.7 cm, mean 18.9 cm (profile is conservative) |
| EKF vs markers | 1.1 cm mean |
| Markers per pose / pose age | median 5 / median 38 ms, p95 54 ms |

The flight plot (section 2.11) overlays the flown height on the plan. Caveat: all values are from the drone's own camera pose,
not independent ground truth. Conditions: daylight (exposure 1.5 ms, gain 1), fresh battery, `VISO_POS_M_NSE 0.05`.

**Cross-question.** *Why is the mean footprint clearance 18.9 cm, not 15?* — The profile is deliberately conservative: it climbs
early and descends late, and over the floor it was still descending from 50 cm.

### T6. What does the controller robustness sweep (latency, noise, rate, bias) show? <span class="lvl i">Intermediate</span>

**Short answer.** For the `flight/` controller on the Python model (worst of 5 seeds): 10 cm mode stays above the floor up to
0.2 s latency, 1.5 cm clearance noise, 7.5 Hz update rate and 8 cm/s vertical bias; it fails at 0.3 s latency or 12 cm/s bias.
20 cm mode keeps ≥ 3.4 cm margin everywhere tested.

**Explanation.** Each parameter was swept with the others nominal, using a generic noisy clearance sensor (independent of the
vision method). The results identify the real limits: latency and the autopilot's vertical bias (baro drift in that design), not
measurement noise. Our measured pose age (38–54 ms) is far below the 0.2 s limit, and the camera rate (≥ 12 poses/s required, ~30
nominal) is above 7.5 Hz. This is the quantitative basis for saying the lower clearance limit is set by the dynamics.

**Cross-question.** *Does it apply to `line_nav.py`?* — Qualitatively; that pipeline uses ArduCopter's position controller and was
not swept in the same way.

### T7. How do we get ground-truth clearance on the real drone? <span class="lvl i">Intermediate</span>

**Short answer.** So far we have no independent ground truth: real-flight numbers come from the camera pose itself. The planned
references were tape-measured box heights and marker positions plus side-view video; the TF-Luna was rejected as too coarse.

**Explanation.** In SITL the simulator gives the truth. On hardware the tape-measured heights and the photo-surveyed marker map are
references for the *terrain*, and the pre-flight check compares the camera's height on the stand with the map (within 3 cm). For
the drone's *height in flight*, options: a side-view camera with a scale behind the course (frame-by-frame height), a second
independent sensor (TF-Luna: min 20 cm, ±6 cm, too coarse at 15 cm), motion capture (restricted lab), or a laser rangefinder
logged but not used. The report draft keeps `[HW: …]` placeholders for these. Be ready to say this plainly.

**Cross-question.** *Then how confident are you in 1.6 cm RMS?* — It is tracking relative to our own measurement: it shows the
controller followed the estimate. Absolute accuracy also depends on calibration and the map (≈ 1–3 cm).

### T8. What do the unit tests and the closed-loop tests cover? <span class="lvl i">Intermediate</span>

**Short answer.** 13 test modules plus `line/test_line.py` (97 test functions, 141 cases with parameters): marker detection on rendered images, pose geometry,
frames, terrain map and profile, Kalman filter, mission logic, the MAVLink bridge, contracts between modules and closed-loop
runs. On 4 Dec: 135 passed, 5 failed, 1 skipped.

**Explanation.** Examples: `test_aruco.py` (detection matches the rendered geometry; a step is seen before the drone reaches the
box), `test_filter.py` (outlier gate, re-init, validity timeout), `test_terrain.py` (registration, step detection),
`test_mission.py` (state machine, failsafes on the Python model), `test_bridge_frames.py` (NED/FLU conversions),
`test_marker_position.py`, `test_sitl.py` (SITL integration, skipped without Docker), `line/test_line.py` (pose from markers,
profile keeps the clearance, pose over terrain). The 5 failures read the live `config/drone.yaml` and map, which changed on
4 Dec (camera at 5 cm / 41.6°, start stand, box heights); the fix is to use fixed test fixtures instead of the live config.

**Cross-question.** *Why do tests depend on live config?* — A shortcut from rapid development; it ties tests to the physical
drone, which changed daily during flight testing.



# 5. Rapid-Fire Viva Revision

## 5.1 Forty short questions

| # | Question | Answer |
|---|---|---|
| 1 | Project goal in one line? | Hold 15 cm above whatever surface is below, autonomously, using one camera reading ArUco markers. |
| 2 | Only sensor for position, height, heading? | The OV9281 camera (markers); the IMU only for attitude and in-between prediction. |
| 3 | Flight controller and firmware? | Radiolink Pixhawk V3.0 (fmuv3), ArduCopter 4.7.3, GUIDED mode. |
| 4 | Companion computer? | Raspberry Pi 4, Python, OpenCV, pymavlink. |
| 5 | Why ArduCopter, not PX4? | PX4 v1.14 does not fit the 1 MB flash of this board class; ArduPilot has a 1 MB build and ExtNav. |
| 6 | Camera? | Arducam OV9281: 1 MP global shutter, mono, 110° lens, processed at 960×600, ~30 fps. |
| 7 | Why global shutter? | All pixels exposed at once, so no skew of the markers while the drone moves or vibrates. |
| 8 | Camera mount? | 41.6° down, portrait, looking out of the tail (mount yaw 180°), 5 cm above gear, 9 cm from centre. |
| 9 | Marker dictionary and size? | DICT_4X4_50, 76 mm black square (printed at 95 %), one about every 10 cm. |
| 10 | How is depth obtained with one camera? | Known marker size fixes the scale; solvePnP (IPPE) gives the full pose. |
| 11 | Why two IPPE solutions? | Planar ambiguity; we keep the one whose normal points up (IMU roll/pitch). |
| 12 | Marker rejection rules? | < 15 px side, > 75° oblique, upward score < 0.3, unknown ID. |
| 13 | How are several markers fused? | Component-wise median; drop > 5 cm from median; average rotations via SVD. |
| 14 | Lone-jump filter? | Drop a one-marker pose > 12 cm from the last accepted pose within 0.5 s. |
| 15 | Message carrying the vision pose? | `VISION_POSITION_ESTIMATE` (NED position + roll/pitch/yaw, capture time in µs). |
| 16 | EKF sources? | `EK3_SRC1_POSXY 6`, `POSZ 6`, `YAW 6` (ExtNav); velocity sources 0. |
| 17 | `VISO_DELAY_MS`? | 60 ms; measured pose age 38 ms median, 54 ms p95. |
| 18 | `VISO_POS_M_NSE`? | 0.05 m; 0.08 caused height bounce, 0.03 followed noise. |
| 19 | Why no barometer? | ±0.5 m swings and +2.4 m drift in prop wash indoors. |
| 20 | Why no compass? | Uncalibrated, indoor magnetic disturbance; markers give course-relative heading. |
| 21 | Why must the Pi set an EKF origin? | Without GPS there is no origin; ArduPilot publishes no local position and refuses GUIDED. |
| 22 | Setpoint message and rate? | `SET_POSITION_TARGET_LOCAL_NED`, position + velocity, 20 Hz. |
| 23 | Path shape? | Minimum-jerk s = 10u³ − 15u⁴ + 6u⁵, T = 1.875·L/v_max. |
| 24 | Height target? | z(x) = highest surface within ±17 cm + 15 cm, cone-dilated with slope climb rate / speed. |
| 25 | Footprint half-length and edge margin? | 12 cm + 5 cm. |
| 26 | Take-off method? | `MAV_CMD_NAV_TAKEOFF`; no setpoints until the 1 s mean height is within 3 cm. |
| 27 | Hold rule? | Pose older than 0.3 s → path pauses, velocity 0. |
| 28 | Land rules (script)? | No pose 1.5 s; EKF ≠ markers 25 cm for 0.5 s; > 25 cm off line/setpoint; > 25 cm above plan 0.5 s; < 4 cm above surface 0.3 s; end of markers. |
| 29 | Autopilot failsafes? | `GUID_TIMEOUT 0.5` hold; `FS_GCS_ENABLE 5` (2 s) land; `FS_EKF_ACTION 1` land; `FS_THR_ENABLE 3` land. |
| 30 | Pi's MAVLink system ID? | 245 (registered as GCS for the heartbeat failsafe). |
| 31 | RC switches? | SwA = motor emergency stop; SwC = Stabilize / Loiter / Guided. |
| 32 | Best real run? | 4 Dec 12:22: 249 cm in 85 s, height 1.6 cm RMS, y 4.6 cm RMS, min footprint clearance 10.3 cm. |
| 33 | SITL box-course results? | 12/12 flights, no floor violations, min clearance 15.8 / 12.1 / 7.1 cm at 20 / 15 / 10 cm. |
| 34 | Calibration result? | ChArUco 5×7 / 35 mm; fx ≈ 682 px (1280 px); RMS 1.05 px; interim. |
| 35 | f at 960 px? | ≈ 511 px. |
| 36 | Depth at 30 cm for 1 px error? | ≈ 2.3 mm (δZ = Z²δs/(fS)). |
| 37 | Cause of 5 Dec runaway climbs? | Vibration + accelerometer clipping → EKF height sinks → height loop climbs. |
| 38 | Main hardware issues? | Yaw imbalance (CCW > CW by ~180 µs), forward CG, loose bracket, vibration, battery sag. |
| 39 | Biggest honest limitation? | Box heights come from the map in the flown pipeline; markers needed everywhere. |
| 40 | Next step? | Rigid mechanics + better calibration; feed vision-measured terrain into the profile; ground-truth video. |

## 5.2 Important definitions

- **Terrain-relative clearance:** vertical distance from the landing-gear bottom to the highest surface under the footprint.
- **Fiducial marker:** an artificial, easily detected pattern with a known geometry used as a visual landmark.
- **Pose:** position + orientation (6 DoF).
- **Intrinsics / extrinsics:** camera-internal parameters (K, distortion) / camera pose in the world.
- **Reprojection error:** pixel distance between detected points and points projected with the estimated model.
- **Innovation:** measurement minus the filter's prediction of it.
- **External navigation (ExtNav):** a position/attitude estimate from an outside system fused by the EKF.
- **Cascade control:** nested loops, inner faster than outer, each setting the target of the next.
- **Feed-forward:** a command computed from the plan (e.g. path velocity), applied without waiting for an error.
- **Dead reckoning:** estimating position by integrating motion (IMU) without absolute fixes; drifts.
- **Ground effect:** extra lift and pressure change near the ground that disturb height control at low altitude.

## 5.3 Important formulas

```eq
Pinhole projection        s·[u, v, 1]ᵀ = K · (R·X + t),   K = [[fx, 0, cx], [0, fy, cy], [0, 0, 1]]
Depth from size           Z = f·S / s          δZ = Z²·δs / (f·S)
Camera from marker        p_cam = p_m + R_cm·(−Rᵀ t),     R_course_cam = R_cm·Rᵀ
Gear point                p_gear = p_cam − R_course_body · o_body
Course ↔ NED              p_NED = F·p,  R_NED = F·R·F,  F = diag(1, −1, −1)
Euler (ZYX) from R        yaw = atan2(R₁₀, R₀₀), pitch = −asin(R₂₀), roll = atan2(R₂₁, R₂₂)
Rotation averaging        R̄ = U·diag(1, 1, det(UVᵀ))·Vᵀ,  where U Σ Vᵀ = svd(mean Rᵢ)
Minimum jerk              s(u) = 10u³ − 15u⁴ + 6u⁵,  u = t/T,  peak speed = 1.875·L/T
Height profile            z(x) = maxₓ′ [ under(x′, 0.17) + c − k·|x − x′| ],  k = climb rate / speed
Vertical feed-forward     v_z = z′(x) · v_x
Kalman (CV model)         F = [[1, Δt], [0, 1]],  Q = σa²·[[Δt⁴/4, Δt³/2], [Δt³/2, Δt²]]
                          K = P⁻Hᵀ(HP⁻Hᵀ + R)⁻¹,  x̂ = x̂⁻ + K(z − Hx̂⁻),  P = (I − KH)P⁻
PID                       u = Kp·e + Ki·∫e dt + Kd·ė
First-order lag           τ·v̇ + v = v_cmd   (ArduCopter vertical, τ ≈ 0.35 s)
Slope feed-forward        v_up = v·tan θ
IMU drift                 position error ≈ ½·b·t²
RMSE                      √( (1/N)·Σ (cᵢ − c*)² )
```

## 5.4 Key technical terms

ArUco · ChArUco · IPPE · PnP · homography · Rodrigues · Brown–Conrady distortion · sub-pixel corner refinement ·
global shutter · EKF3 · ExtNav · `VISION_POSITION_ESTIMATE` · `SET_POSITION_TARGET_LOCAL_NED` · GUIDED ·
GCS failsafe · EKF failsafe · minimum-jerk trajectory · cone dilation · footprint · innovation gate · median outlier
rejection · SVD projection · SITL · MAVLink 2 · NED / FLU / FRD.

## 5.5 Commonly confused concepts

| Pair | Difference |
|---|---|
| Clearance vs altitude | Clearance: above the local surface; altitude: above a fixed reference (floor/take-off) |
| Accuracy vs precision | Accuracy: closeness to truth (needs ground truth); precision: repeatability (jitter). Our 1.6 cm RMS is tracking precision w.r.t. our own estimate |
| Position vs pose | Pose = position + orientation |
| Intrinsic vs extrinsic | Camera-internal (K, distortion) vs camera placement (R, t) |
| Global vs rolling shutter | All pixels at once vs row by row (skews moving objects) |
| Drift vs noise | Drift: error that grows over time (integration); noise: random error that does not accumulate |
| Velocity vs position setpoints | Velocity-only accumulates errors; position + velocity corrects them |
| GUID_TIMEOUT vs FS_GCS | Setpoints stale 0.5 s → hold; heartbeat lost 2 s → land |
| EKF prediction vs update | Prediction: IMU propagates the state; update: a measurement corrects it |
| Hold vs land rule | Pose > 0.3 s old → hold; > 1.5 s → land |
| `line/` vs `flight/` | Flown: map heights + ArduCopter position control; SITL only: vision-measured terrain + Pi PID |
| Planar ambiguity vs outlier | Ambiguity: two valid poses of one marker; outlier: a wrong marker/ID/map entry |

