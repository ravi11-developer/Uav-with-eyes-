# Vision-Based Terrain Clearance Control: technical report (draft)

EC4.402 Introduction to UAV Design · Project 3 · Team Pushpak Vimaan
**Draft from the pre-hardware phase (31 Oct 2026; autopilot switched to ArduCopter and all flight simulations re-run
on 28 Nov 2026).** Simulation results are filled in. Every `[HW: …]` marks a hardware result to add during the
hardware week (`docs/test_plan.md` says how to measure each one).

## 1. Problem and requirements
Fly a quadcopter autonomously over a cardboard terrain course (boxes of different heights, ramps, a narrow box) while
holding a constant **terrain-relative clearance**, measured primarily by **vision**. A downward ToF/LiDAR/ultrasonic
sensor may not be the primary terrain-distance source.
Target clearance: **10 cm**, approached in the order **20 → 15 → 10 cm** on the same hardware with only a
configuration change (`config/modes.yaml`). Speed is not a requirement (0.1–0.2 m/s).

## 2. System overview
| Block | Hardware | Software |
|---|---|---|
| Vision | Arducam B0266: 2 × OV9281 global shutter, 1280 × 800, HFOV 75°, baseline 60 mm, hardware-synced; 850 nm IR dot projector | `camera/arducam.py`, `perception/depth.py` |
| Companion | Raspberry Pi 5 (8 GB) | `clearance_sources/vision.py`, `flight/mission.py`, `flight/controller.py`, `flight/bridge.py` |
| Flight controller | Pixhawk 2.4.8, **ArduCopter 4.7.3**, GUIDED mode | `ardupilot/params_pushpak.parm` |
| State estimation | barometer + IMU (ArduPilot EKF3), MicoAir MTF-01 optical flow via the Pi | EKF3 sources, `flight/mtf01.py` |
| Ground truth | MTF-01 ToF (logged only), optional Sharp GP2Y0A41, side-view video | `tools/analyze_logs.py` |

**Autopilot choice.** The pre-hardware work used PX4 v1.14. Pixhawk 2.4.8 clones often expose only 1 MB of flash,
which PX4 v1.14 does not fit, while ArduPilot ships an official 1 MB build (`Pixhawk1-1M`). The team therefore
switched to ArduCopter before the hardware week. The companion software talks MAVLink to either autopilot; the
changes were the bridge (GUIDED instead of OFFBOARD, take-off by command, EKF origin), the parameters and the SITL
setup (`ardupilot/PARAMS_NOTES.md`). All flight results below are from **ArduCopter 4.7.3 SITL**.

Geometry: the camera looks **60° below horizontal**, **120 mm** above the gear bottom (design value; measured
`[HW: … mm]`) and **100 mm** ahead of the centre. At 10 cm clearance the view spans 0.12–0.42 m ahead of the
drone centre; at 20 cm, 0.12–0.57 m.

## 3. Vision system
- **Stereo matching:** frames are rectified (calibration: `perception/calibration.py`) and down-scaled to 320 × 200.
  OpenCV SGBM then runs with 96 disparities (minimum range 0.13 m) and block 5. The **850 nm dot projector** adds
  texture to plain cardboard.
- **Depth resolution:** one pixel of disparity at the view centre is ≈ 5 mm at 10 cm mode and ≈ 11 mm at 20 cm mode.
  Sub-pixel SGBM gives a median height error of 0.15–0.3 mm on rendered flat floor
  (`reports/perception_report.md`).
- **Calibration** (synthetic boards): RMS 0.077 px, baseline 60.0 mm, rectified row error 0.05 px mean.
  `[HW: real calibration RMS, baseline, row error]`.

## 4. Terrain detection and estimation
- Points are levelled with the camera tilt and the drone's roll/pitch into a yaw-free frame whose origin is the gear
  bottom.
- Per 1 cm bin along the course, the 95th-percentile height gives a profile of the highest surface. Sequential
  RANSAC (`fit_planes`) is available for plane segmentation.
- **Key design point: the footprint is never in view** (nearest visible ground ≈ 0.12 m ahead). The profiles are
  therefore fused into a **1-D terrain map along the course**. Each new profile is **registered in height against the
  already-mapped overlap**, which is visual odometry in z. The map is thereby independent of barometer drift (the autopilot's
  vertical-speed error was up to 6.6 cm/s in PX4 SITL, ~1 cm/s in ArduCopter SITL, and is unknown on hardware).
- **Step detection:** the first bin ahead that rises more than 2 cm above the current surface (up-steps take priority
  over drops), giving the step height and distance.

## 5. Clearance estimation
Clearance = filtered gear height (Kalman, constant velocity, 4σ outlier gate, 0.5 s validity timeout) − the highest
mapped surface under the footprint (±1 bin padding, so the estimate errs on the safe side). A disparity-quality gate
rejects untextured views (< 25 % valid pixels).

**Accuracy (rendered images, along the drone's real path, all scene types):**

| | with IR dots | plain cardboard |
|---|---|---|
| p95 \|error\| | 0.12–0.91 cm | 0.57–3.63 cm |
| max optimistic error (says more room than there is) | ≤ 0.1 cm | ≤ 0.1 cm |
| mean bias | −0.1 … −0.65 cm (conservative) | −0.4 … −1.1 cm |

`[HW: same table from the props-off hand-carry test T2, vision vs tape measure / MTF-01 ToF]`

## 6. State estimation
ArduCopter EKF3 uses the **barometer as the height source** (`EK3_SRC1_POSZ 1`). The vision clearance reaches the
autopilot as a MAVLink range finder (`RNGFND1_TYPE 10`, `DISTANCE_SENSOR` at the control rate), but it is **never
used as height** (`EK3_RNG_USE_HGT -1`). ArduPilot only uses it as height above ground for the flow scaling and logs
it. In PX4 SITL the default range-as-height made the height estimate run away by ±1.5 m over boxes. ArduPilot's own
surface tracking and range-finder terrain use are switched off (`SURFTRAK_MODE 0`, `WP_RFND_USE 0`), so only the Pi's
controller flies by the clearance. Horizontal velocity comes from the MTF-01 optical flow (`EK3_SRC1_VELXY 5`;
GPS off indoors). The Pi sets the EKF origin at start-up, without which ArduPilot has no local position indoors.
The MTF-01 is wired to the Pi, not the Pixhawk: ArduPilot's MAVLink range finder accepts every `DISTANCE_SENSOR`,
so this is the only way to guarantee its ToF is **logged only**. The Pi forwards just the flow.
`[HW: hover position drift with flow, EKF innovation levels]`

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
  - vision lost → hover, then land;
  - below the floor (½ setpoint) → stop and climb at full rate;
  - blind take-off capped at 0.4 m;
  - **touch-down in flight → LAND.** ArduCopter's land detector makes GUIDED ignore setpoints once landed. A 5 cm
    SITL run touched down and, before this rule, sat armed on the floor;
  - pilot takeover at any time by flipping the mode switch to Loiter/Stabilize (GUIDED has no stick override) ends
    the mission;
  - Pi lost → ArduCopter holds after 0.5 s (`GUID_TIMEOUT`) and lands after 2 s without the Pi's heartbeat
    (`FS_GCS_ENABLE 5`); RC lost → land; low battery → land.

## 8. Results: clearance-tracking error
**ArduCopter 4.7.3 SITL, full courses, reboot before every flight** (`reports/verification/summary.md`).
"Fake" = clearance computed from the simulator's true pose; "vision" = rendered stereo images → the full vision
pipeline in the loop.

| course | mode | min true clearance (fake / vision) | floor | RMSE vs setpoint (fake / vision) | completed |
|---|---|---|---|---|---|
| boxes course | 20 cm | 17.9 / 17.8 cm | 10 cm | 4.0 / 4.1 cm | 2/2 |
| boxes course | 15 cm | 13.2 / 12.8 cm | 7.5 cm | 4.0 / 3.7 cm | 2/2 |
| boxes course | 10 cm | 7.5 / 7.6 cm | 5 cm | 3.8 / 3.9 cm | 2/2 |
| continuous landscape | 20 cm | 17.2 / 16.3 cm | 10 cm | 3.4 / 3.1 cm | 2/2 |
| continuous landscape | 15 cm | 12.5 / 13.1 cm | 7.5 cm | 2.9 / 2.9 cm | 2/2 |
| continuous landscape | 10 cm | 7.2 / 7.7 cm | 5 cm | 2.3 / 2.4 cm | 2/2 |

All 12 flights completed with **no floor violations**. Vision was valid 100 % of the time and never more than 0.27 cm
optimistic. The RMSE is against the setpoint, so it includes the deliberate climbs before each box. Most of it comes
from the planned pre-climbs and from the descent after each drop at ≤ 0.15 m/s (the slowest recovery per flight
was 1.9–4.2 s). On the
box tops the 10 cm mode tracks within 0.2–0.8 cm RMSE. These numbers match the earlier PX4 SITL acceptance
(min 7.2–7.6 cm at 10 cm, 12.6–13.7 cm at 15 cm, 18.3–18.7 cm at 20 cm) within ~1–2 cm.

**Below 10 cm** (`reports/clearance_limit.md`): with ArduCopter the practical limit is **8 cm**. In SITL with vision
in the loop, 8 cm gave a min of 3.9–5.0 cm over a 4 cm floor, with no touch. 6 cm held only with an ideal sensor (min
2.9–3.5 cm at the 3 cm floor) and failed with vision in the loop (a ±6 cm limit cycle). 5 cm touched. In the Python
model (116 flights per case), 6 cm never touched but 5 cm touched 3 times under harsh conditions. The PX4-era limit was
6 cm. The difference comes from ArduCopter's slew-limited vertical response (τ ≈ 0.35 s, overshoot ~0.4 s after the
command stops) and from the laptop renderer, which limits SITL vision runs to ~10 Hz.

**Robustness** (`reports/robustness.md`, Python model updated for ArduCopter, worst of 5 seeds):
- 10 cm mode keeps ≥ +1.8 cm margin at default settings, and stays above the floor with latency up to 0.2 s, noise
  up to 1.5 cm, rates down to 7.5 Hz and a vz bias σ up to 8 cm/s.
- 20 cm mode keeps ≥ +3.4 cm margin.
- Both fail only at 0.3 s latency (10 cm mode) or a 12 cm/s bias σ, where one seed's bias exceeds the 0.25 m/s maximum
  climb command.

`[HW: per-terrain RMSE and minimum clearance at 20 / 15 / 10 cm from flights T5–T10, with video]`

## 9. Discussion and limitations
- All vision results so far use rendered images; real texture, blur and vibration are the main risk.
- Terrain is treated as 1-D along the course.
- The Pi 5 frame rate is estimated (18–25 Hz) `[HW: measured]`. In SITL the laptop's image *renderer* limits the
  vision-in-the-loop runs to ~10 Hz (84–103 ms per tick). That costs more latency than the Pi's vision pipeline
  should, which matters most below 10 cm.
- The physical lower limit for clearance is set by height wobble, latency and the autopilot's vertical response,
  not by the sensors.
- Pilot takeover in GUIDED is by mode switch only; this must be practised before autonomous flights.

## 10. Reproducibility
```bash
python -m pytest                         # unit + closed-loop tests
sitl/ardupilot.sh build                  # once: ArduCopter 4.7.3 SITL image (Docker)
sitl/verify_all.sh                       # ArduCopter SITL acceptance -> reports/verification/
WAIT_S=30 sitl/live_demo.sh 10cm landscape   # live demo: ArduCopter SITL + camera/depth/IR view (QGC on UDP 14550)
python -m tools.eval_perception          # perception accuracy tables
python -m tools.robustness               # robustness sweeps
```
