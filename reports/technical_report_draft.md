# Vision-Based Terrain Clearance Control: technical report (draft)

EC4.402 Introduction to UAV Design · Project 3 · Team Pushpak Vimaan
**Draft from the pre-hardware phase (31 Oct 2026).** Simulation results are filled in. Every `[HW: …]` marks a
hardware result to add during the hardware week (`docs/test_plan.md` says how to measure each one).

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
| Flight controller | Pixhawk 2.4.8, PX4 v1.14 | `px4/params_pushpak.params` |
| State estimation | barometer + IMU (PX4 EKF2), MicoAir MTF-01 optical flow | EKF2 config, `flight/mtf01.py` (option B) |
| Ground truth | MTF-01 ToF (logged only), optional Sharp GP2Y0A41, side-view video | `tools/analyze_logs.py` |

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
  already-mapped overlap**, which is visual odometry in z. The map is thereby independent of barometer drift; PX4's
  vertical-speed error was up to 6.6 cm/s in SITL.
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
PX4 EKF2 uses the **barometer as height reference** (`EKF2_HGT_REF 0`), with **range fusion as height disabled**
(`EKF2_RNG_CTRL 0`). In SITL the default range-as-height made the height estimate run away by ±1.5 m over boxes.
Horizontal position comes from the MTF-01 optical flow (GPS off indoors). The vision clearance is sent to PX4 as
DISTANCE_SENSOR at the control rate, for logging and the terrain estimate. The MTF-01 ToF is **logged only**.
`[HW: hover position drift with flow, EKF innovation levels]`

## 7. Terrain-clearance controller and autonomous navigation
- **Clearance loop** (`flight/controller.py`): PID on clearance error (kp 2, ki 1, kd 0.25). The I term is sized to
  cancel PX4's vertical-velocity bias, with saturation-based anti-windup.
- **20 cm mode, climb-while-moving:** when an up-step is seen, the target becomes setpoint + step height, and forward
  speed is capped so the climb completes before the edge.
- **15/10 cm modes, stop-climb-go:** stop before the step, climb, fly over, follow.
- **Feed-forward and descent rules:** uphill slope feed-forward v·tan(slope). No descent into a gap while below the
  height the next up-step needs.
- **Mission** (`flight/mission.py`): TAKEOFF → CLIMB → FOLLOW → END → LAND.
  - The pilot arms and selects OFFBOARD to start.
  - A course-line hold keeps the drone on the boxes.
- **Failsafes:**
  - vision lost → hover, then land;
  - below the floor (½ setpoint) → stop and climb at full rate;
  - blind take-off capped at 0.4 m;
  - RC override at any time ends the mission;
  - offboard loss → PX4 Hold.

## 8. Results: clearance-tracking error
**PX4 v1.14 SITL (Gazebo), full courses, fresh simulator per flight** (`reports/verification/summary.md`):

| course | mode | min true clearance (fake sensor / vision in the loop) | floor | RMSE vs target |
|---|---|---|---|---|
| boxes course | 20 cm | 18.3 / 18.7 cm | 10 cm | 3.8–4.2 cm |
| boxes course | 15 cm | 13.1 / 13.7 cm | 7.5 cm | 4.2–4.4 cm |
| boxes course | 10 cm | 7.6 / 7.4 cm | 5 cm | 4.3–4.4 cm |
| continuous landscape | 20 cm | 18.6 / 18.5 cm | 10 cm | 2.6–3.0 cm |
| continuous landscape | 15 cm | 13.3 / 12.6 cm | 7.5 cm | 3.1–3.2 cm |
| continuous landscape | 10 cm | 7.4 / 7.2 cm | 5 cm | 2.6–2.8 cm |

The RMSE is measured against the controller's target, which includes the deliberate climbs before each box. Most of
the residual comes from the time to descend after each drop (recovery 1.2–2.6 s at 0.15 m/s).

**Robustness** (`reports/robustness.md`): 20 cm mode keeps ≥ 4.6 cm margin to the floor under latency up to 0.3 s,
noise up to 1.5 cm, control rates down to 7.5 Hz, and PX4 vz-bias σ up to 8 cm/s. 10 cm mode is marginal in the worst
simulated cases (latency ≥ 0.1–0.2 s or vz-bias σ ≥ 12 cm/s).

`[HW: per-terrain RMSE and minimum clearance at 20 / 15 / 10 cm from flights T5–T10, with video]`

## 9. Discussion and limitations
- All vision results so far use rendered images; real texture, blur and vibration are the main risk.
- Terrain is treated as 1-D along the course.
- The Pi 5 frame rate is estimated (18–25 Hz) `[HW: measured]`.
- The physical lower limit for clearance is set by height wobble, not by the sensors.

## 10. Reproducibility
```bash
python -m pytest                         # unit + closed-loop tests
sitl/verify_all.sh                       # PX4 SITL acceptance (Docker)
WAIT_S=30 sitl/live_demo.sh 10cm landscape   # live demo: Gazebo + camera/depth/IR view
python -m tools.eval_perception          # perception accuracy tables
python -m tools.robustness               # robustness sweeps
```
