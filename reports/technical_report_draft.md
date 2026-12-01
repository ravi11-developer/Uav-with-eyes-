# Vision-Based Terrain Clearance Control: technical report (draft)

EC4.402 Introduction to UAV Design · Project 3 · Team Pushpak Vimaan
**Draft, updated 1 Dec 2026** for the current design: **one camera reading ArUco markers** on a Raspberry Pi 4,
ArduCopter 4.7.3. Simulation results are filled in. Every `[HW: …]` marks a hardware result to add
(`docs/test_plan.md` says how to measure each one). The stereo pipeline the team built first is described in §9
with its results.

## 1. Problem and requirements
Fly a quadcopter autonomously over a cardboard terrain course (boxes of different heights, ramps, a narrow box) while
holding a constant **terrain-relative clearance**, measured primarily by **vision**. A downward ToF/LiDAR/ultrasonic
sensor may not be the primary terrain-distance source.
Target clearance: **10 cm**, approached in the order **20 → 15 → 10 cm** on the same hardware with only a
configuration change (`config/modes.yaml`). Speed is not a requirement (0.1–0.2 m/s). The course is indoors, ≤ 3 m
long, and the team was allowed to put markers on it.

## 2. System overview
| Block | Hardware | Software |
|---|---|---|
| Vision | **One Arducam OV9281** (one board of the B0266 kit): 1 MP global shutter, monochrome, M12 lens, HFOV 75°, used at 640 × 400. **ArUco markers** (`DICT_4X4_50`, 80 mm, one every 10 cm) glued on every surface | `camera/mono.py`, `perception/aruco.py` |
| Companion | Raspberry Pi 4 Model B | `clearance_sources/aruco.py`, `flight/marker_position.py`, `flight/mission.py`, `flight/controller.py`, `flight/bridge.py` |
| Flight controller | Radiolink Pixhawk V3.0 (fmuv3), **ArduCopter 4.7.3**, GUIDED mode | `ardupilot/params_pushpak.parm` |
| State estimation | IMU + barometer (height) + compass (heading), **horizontal position from the markers** (`VISION_POSITION_ESTIMATE`), ArduPilot EKF3. No GPS, no optical flow | EKF3 sources, `flight/marker_position.py` |
| Ground truth | tape-measured marker map, side-view video; Benewake TF-Luna logged only (20 cm mode) | `tools/analyze_logs.py`, `flight/tfluna.py` |

**Design history.** The pre-hardware work used PX4 v1.14 and a stereo camera (two OV9281 on a CamArray HAT, Pi 5,
850 nm IR dot projector). The autopilot moved to ArduCopter on 28 Nov 2026: Pixhawk 2.4.8-class boards often expose
only 1 MB of flash, which PX4 v1.14 does not fit, while ArduPilot ships a 1 MB build (`ardupilot/PARAMS_NOTES.md`).
On 1 Dec 2026 the sensing moved to one camera + ArUco markers on a Pi 4 (team decision): the MTF-01 optical flow
sensor was not available, and markers give a direct, much lighter measurement of both clearance and position
(`Debug/Indoor_Autonomy_ArUco.md`). The controller, mission, terrain map, filter and failsafes were kept; only the
vision front end and the position source changed. All flight results below are from **ArduCopter 4.7.3 SITL**.

Geometry: the camera looks **45° below horizontal**, turned 90° (**portrait**, the 75° side along the course),
**120 mm** above the gear bottom (design value; measured `[HW: … mm]`) and **100 mm** ahead of the centre. It sees
7–11 markers at 10 and 20 cm clearance, and a box-top marker ≥ 37 cm before the drone reaches a 15 cm box in
10 cm mode. The 60° mount planned for stereo would see it too late (`Debug/Indoor_Autonomy_ArUco.md` §4).

## 3. Vision system
- **Markers:** `DICT_4X4_50` (largest cells for a given size), 80 mm black square, IDs 0–39, one row along the
  centre line, one every 10 cm, on every floor section, box top and ramp, with the first and last tile flush with
  each surface's edges. Printed at 100 %, matte paper, glued down flat.
- **Detection and pose:** OpenCV `ArucoDetector`, then `solvePnP(SOLVEPNP_IPPE_SQUARE)` with the calibrated camera
  matrix and the known marker size gives each marker's pose. One camera is enough because the size is known.
  Detections smaller than 15 px or seen at more than 75° are ignored.
- **Calibration:** ChArUco board (7 × 10, 25 mm, `DICT_5X5_100`, so it is never mistaken for a terrain marker)
  `[HW: reprojection error, focal length]`. A 2 % calibration error adds ~4–6 mm to the distance.
- **Accuracy (rendered camera images, per frame, median of the visible markers):** 1–3 mm RMS, worst 3–11 mm for
  every mount tested (`Debug/aruco/check_detection.py`) `[HW: bench distances at 22 / 27 / 32 cm vs tape]`.
- **Rate:** ArUco on 640 × 400 grey is much lighter than stereo matching; target ≥ 15 Hz on the Pi 4 `[HW: measured]`.

## 4. Terrain detection and estimation
- Each visible marker gives the plane of the surface it is glued to. Points on every visible tile are levelled with
  the camera tilt and the drone's roll/pitch into a yaw-free frame whose origin is the gear bottom. A marker on a
  ramp gives the slope directly.
- **The heights are measured, not looked up.** The tape-measured marker map holds only X, Y and is used for the
  drone's position and as ground truth, never for the clearance.
- **Key design point: the footprint is never in view** (the camera looks ahead). The measurements are fused into a
  **1-D terrain map along the course** (`perception/terrain.py`). Each new view is **registered in height against
  the already-mapped overlap** (visual odometry in z), so the map does not depend on barometer drift.
- **Step detection:** the first bin ahead that rises more than 2 cm above the current surface (up-steps take
  priority over drops), giving the step height and distance.

## 5. Clearance estimation
Clearance = filtered gear height (Kalman, constant velocity, 4σ outlier gate, 0.5 s validity timeout,
`perception/filter.py`) − the highest mapped surface under the footprint (±1 bin padding, so the estimate errs on the
safe side). The Pi sends it to ArduCopter as `DISTANCE_SENSOR` at 20 Hz.

**In the loop (ArduCopter SITL, 12 flights, simulated camera with 50 ms delay, 0.3 px noise, 2 % missed
detections):** clearance error RMS 22–48 mm per flight, optimistic error p99 9–15 mm (says more room than there is),
valid all the time (no vision-lost hovers) (`reports/nomocap/summary.md`).
`[HW: same numbers from the hand-carry test T2, clearance vs tape measure / marker map]`

## 6. State estimation
ArduCopter EKF3 uses the **barometer as the height source** (`EK3_SRC1_POSZ 1`). The vision clearance reaches the
autopilot as a MAVLink range finder (`RNGFND1_TYPE 10`), but it is **never used as height**
(`EK3_RNG_USE_HGT -1`); ArduPilot only logs it. In PX4 SITL the default range-as-height made the height estimate run
away by ±1.5 m over boxes. ArduPilot's own surface tracking is off (`SURFTRAK_MODE 0`, `WP_RFND_USE 0`), so only
the Pi's controller flies by the clearance.

**Horizontal position from the markers.** Indoors there is no GPS and no optical flow, and GUIDED refuses to fly
without a position. Every marker has a unique ID and a tape-measured X, Y position (`config/markers_course.yaml`).
For each visible marker, its pose gives the camera's offset from it, and so the drone's position on the course.
The median over the visible markers is sent as `VISION_POSITION_ESTIMATE` with the capture time
(`flight/marker_position.py`; `EK3_SRC1_POSXY 6`, `VISO_TYPE 1`, `VISO_DELAY_MS 50`, `GPS1_TYPE 0`,
`FLOW_TYPE 0`). The Pi also sets the EKF origin at start-up. With no marker in view there is no position: the
mission hovers, then lands, and the EKF failsafe lands (`FS_EKF_ACTION 1`).
`[HW: hover position drift over markers, EKF innovation levels, measured camera-to-message delay]`

**TF-Luna.** Wired to the Pi, never the Pixhawk (ArduPilot's MAVLink range finder accepts every
`DISTANCE_SENSOR`, so this is the only way to guarantee it is **logged only**). Minimum range 0.2 m and ±6 cm make it
a rough cross-check in 20 cm mode only (SITL: valid 95 % of samples, 21 mm RMS).

**Autopilot vertical response (measured in ArduCopter SITL).** GUIDED velocity steps follow a first-order lag with
τ ≈ 0.35 s. While commanded to hover, the drift was ~0.8 cm/s just after take-off and ±0.3 cm/s afterwards. The
controller's bias observer uses τ = 0.35 s. The Python vehicle model used for the fast tests and sweeps keeps a
deliberately conservative vz-bias σ of 4 cm/s, because real barometer drift and ground effect will be worse than SITL
`[HW: measured vz tracking error from the .bin]`.

## 7. Terrain-clearance controller and autonomous navigation
- **Clearance loop** (`flight/controller.py`): PID on clearance error (kp 2, ki 1, kd 0.25) plus a disturbance
  observer that cancels the autopilot's vertical-velocity bias. Anti-windup is saturation-based.
- **20 cm mode, climb-while-moving:** when an up-step is seen, the target becomes setpoint + step height, and forward
  speed is capped so the climb completes before the edge.
- **15/10 cm modes, stop-climb-go:** stop before the step, climb, fly over, follow.
- **Feed-forward and descent rules:** uphill slope feed-forward v·tan(slope). No descent into a gap while below the
  height the next up-step needs.
- **Mission** (`flight/mission.py`): TAKEOFF → CLIMB → FOLLOW → END → LAND.
  - The pilot arms and selects **GUIDED** to start.
  - Take-off is `MAV_CMD_NAV_TAKEOFF` to setpoint + 5 cm (0.15–0.40 m). ArduCopter does not lift off from GUIDED
    velocity setpoints, and a setpoint during the ~3 s motor spool-up cancels the take-off on the ground (found in
    SITL). So the mission sends none until the drone is near the take-off height. ArduCopter overshoots the take-off
    height by ~10 cm (0.15 → ~0.26 m in SITL) before the clearance loop takes over.
  - A course-line hold keeps the drone on the boxes.
- **Failsafes:**
  - vision lost (no readable marker) → hover, then land; with marker position, no marker also means no position,
    so ArduCopter's EKF failsafe lands too (`FS_EKF_ACTION 1`);
  - below the floor (½ setpoint) → stop and climb at full rate;
  - blind take-off capped at 0.4 m;
  - **touch-down in flight → LAND.** ArduCopter's land detector makes GUIDED ignore setpoints once landed. A 5 cm
    SITL run touched down and, before this rule, sat armed on the floor;
  - pilot takeover at any time by flipping the mode switch to Loiter/Stabilize (GUIDED has no stick override) ends
    the mission;
  - Pi lost → ArduCopter holds after 0.5 s (`GUID_TIMEOUT`) and lands after 2 s without the Pi's heartbeat
    (`FS_GCS_ENABLE 5`); RC lost → land; low battery → land.

## 8. Results: clearance-tracking error
**ArduCopter 4.7.3 SITL, GPS and optical flow off, full courses, 2 seeds each, ArduCopter rebooted before every
flight** (`sitl/verify_nomocap.sh`, `reports/nomocap/summary.md`). The camera is simulated (what the OV9281 would
detect, with delay, noise and misses); the drone flies on the EKF position from the markers, and the truth is used
only by the simulated camera and for scoring.

| course | mode | min true clearance | floor | clearance RMSE vs setpoint | position error RMS / worst | completed |
|---|---|---|---|---|---|---|
| boxes course | 20 cm | 18.1 cm | 10 cm | 7.7 cm | 10 / 21 mm | 2/2 |
| boxes course | 15 cm | 12.2 cm | 7.5 cm | 7.2 cm | 8 / 16 mm | 2/2 |
| boxes course | 10 cm | 7.9 cm | 5 cm | 6.7 cm | 7 / 13 mm | 2/2 |
| continuous landscape | 20 cm | 15.8 cm | 10 cm | 5.7 cm | 10 / 18 mm | 2/2 |
| continuous landscape | 15 cm | 12.1 cm | 7.5 cm | 4.6 cm | 8 / 15 mm | 2/2 |
| continuous landscape | 10 cm | 7.1 cm | 5 cm | 4.4 cm | 7 / 14 mm | 2/2 |

All 12 flights finished and landed with **no floor violations** and no vision-lost hovers. Cross-track drift stayed
under 17 mm. The RMSE is against the setpoint, so it includes the deliberate climbs before each box: the 45° camera
sees steps earlier than the stereo setup did, so the drone climbs earlier and the RMSE is higher than the stereo
runs in §9 (4 cm) while the clearance estimate itself is mm-level.

**Stress tests** (10 cm mode, boxes course, 2 seeds each, `sitl/verify_stress.sh`, `reports/method_comparison.md`):

| scenario | result | min true clearance | position error, worst |
|---|---|---|---|
| harsh camera: 1 px noise, 20 % missed detections, 100 ms delay | 2/2 finished | 6.7 cm | 21 mm |
| no readable markers 2.3–2.7 m (floor before the 15 cm box) | 2/2 finished | 7.3 cm | 13 mm |
| no readable markers 3.7–4.0 m (most of the 20 cm box top) | 2/2 finished | 7.1 cm | 12 mm |
| no readable markers for 1 m (longer than the camera sees) | 2/2 hovered, then landed | 9.0 cm | 44 mm; while blind it drifted up to 9.6 cm and the estimate was up to 32 cm off |

Gaps of up to 30–40 cm in the markers are harmless; a gap longer than the camera's view ends the flight with a
blind landing, so the real course must have markers everywhere.

**Position source compared with motion capture** (same 12 flights, simulated mocap position instead of the markers,
`reports/method_comparison.md`): the clearance results are the same (RMSE 6.0 cm mean for both; lowest true
clearance in 10 cm mode 7.1 cm with markers, 7.9 cm with mocap). Mocap gives a better position (RMS 5.1 mm vs
8.4 mm) and keeps working without markers.

**Controller robustness** (`reports/robustness.md`, Python vehicle model with a generic noisy clearance sensor, worst
of 5 seeds; independent of the vision method): 10 cm mode keeps ≥ +1.8 cm margin and stays above the floor with
latency up to 0.2 s, noise up to 1.5 cm, rates down to 7.5 Hz and a vz bias σ up to 8 cm/s; 20 cm mode keeps
≥ +3.4 cm. Both fail only at 0.3 s latency (10 cm mode) or a 12 cm/s bias σ.

`[HW: per-terrain RMSE and minimum clearance at 20 / 15 / 10 cm from flights T5–T10, with video]`

## 9. The method tried first: stereo vision
Before the hardware changed, the team built and tested a stereo pipeline: two OV9281 (60 mm baseline, hardware
synced) on a CamArray HAT, a Pi 5, and an 850 nm IR dot projector to add texture to plain cardboard. Frames were
rectified and matched with OpenCV SGBM at 320 × 200 (96 disparities), and the 95th-percentile height per 1 cm bin
fed the same terrain map, filter and controller as the ArUco method. Code: `camera/arducam.py`,
`perception/depth.py`, `clearance_sources/vision.py`, `sim/stereo_renderer.py`, `sitl/run_sil.py`.

- **Accuracy on rendered images** (`reports/perception_report.md`): p95 |error| 0.12–0.91 cm with IR dots, 0.57–3.63 cm
  on plain cardboard; never more than 0.1 cm optimistic.
- **ArduCopter SITL, 12 flights** (`reports/verification/summary.md`): all completed, no floor violations, min true
  clearance 7.6 / 12.8 / 17.8 cm (boxes course, 10 / 15 / 20 cm), RMSE vs setpoint 2.4–4.1 cm.
- **Below 10 cm** (`reports/clearance_limit.md`): with ArduCopter the practical limit was **8 cm** (min 3.9–5.0 cm over a
  4 cm floor). 6 cm held only with an ideal sensor; 5 cm touched. The limit comes from ArduCopter's slew-limited
  vertical response (τ ≈ 0.35 s) and the ~10 Hz laptop renderer. Not yet re-run with ArUco.

Why it was replaced: the team moved to a Pi 4 with one camera, stereo matching is heavy for a Pi 4, plain cardboard
needs the projector, and without optical flow the drone also needs a horizontal position, which the markers give
for free.

## 10. Discussion and limitations
- All vision results so far are simulated; real lens, focus, lighting, motion blur and vibration are the main risk.
- **Markers are required everywhere the camera looks**: with no marker there is neither clearance nor position.
  Markers must stay flat in prop wash.
- The position is only as good as the tape-measured marker map; an error there shows up as a jump.
- The compass is the heading source; on the real drone it was uncalibrated on 1 Dec (`Debug/Session_Report_2026-12-01.md`).
- Terrain is treated as 1-D along the course.
- The physical lower limit for clearance is set by height wobble, latency and the autopilot's vertical response,
  not by the sensors.
- Pilot takeover in GUIDED is by mode switch only; this must be practised before autonomous flights.

## 11. Reproducibility
```bash
python -m pytest                                    # unit + closed-loop tests
python -m tools.robustness                          # controller robustness sweeps
sitl/ardupilot.sh build                             # once: ArduCopter 4.7.3 SITL image (Docker)
sitl/verify_nomocap.sh                              # ArUco clearance + marker position, 12 flights -> reports/nomocap/
POSITION=aruco PARAMS=ardupilot/params_sitl_extnav.parm OUT=reports/stress_nomocap sitl/verify_stress.sh
python -m tools.method_report reports/nomocap/summary.jsonl --out reports/nomocap > reports/nomocap/summary.md
# stereo method (§9):
sitl/verify_all.sh                                  # -> reports/verification/
python -m tools.eval_perception                     # perception accuracy tables
```
