# Test plan (hardware)

Current setup: one OV9281 reading ArUco markers on a Pi 4; the markers give both the clearance and the horizontal position
(no optical flow). The short step-by-step version with the setup steps is `Debug/Indoor_Autonomy_ArUco.md` §7.
**Props stay on: every bench and hand-carry test is done with the flight battery unplugged.**

Order: **bench → hand carry (battery unplugged) → tethered hover → 20 cm → 15 cm → 10 cm**, each over flat ground first, then boxes, then the ramp.
Advance only when the current step passes. Every flight uses the checklists (`docs/checklists.md`) and produces
a Pi CSV + an ArduCopter `.bin` DataFlash log, analysed with `tools/analyze_logs.py`. Ground truth: phone on a tripod, side view against a
wall tape measure, and the tape-measured marker map (+ the optional TF-Luna log in 20 cm mode).

The pass numbers come from the simulation (ArduCopter SITL, ArUco clearance + marker position in the loop, `reports/nomocap/`, `reports/method_comparison.md`) with margin for real-world noise.

| # | Test | Setup | Pass criteria |
|---|---|---|---|
| T0 | **Bench, battery unplugged** | Pixhawk on USB + Pi + camera on the bench | ArduCopter boots, params load twice with a reboot (`tools/load_params ardupilot/params_pushpak.parm --check-only`: 0 problems), DISTANCE_SENSOR and VISION_POSITION_ESTIMATE from the Pi ≥ 10 Hz in QGC's MAVLink Inspector with markers in view, no PreArm messages except the expected ones, kill switch and mode switch work. Motor test only as a live flight (`docs/checklists.md`). |
| T1 | **Camera check** | Pi only | `rpicam-still --list-cameras` lists the ov9281, focus locked at 30 cm, ChArUco calibration reprojection error < 0.5 px, ArUco detection ≥ 15 Hz at 640 × 400 on the Pi 4, distance to a marker at 22 / 27 / 32 cm within ±5 mm. |
| T2 | **Hand carry, battery unplugged** | Whole drone carried by hand over flat floor and a box at ~10 and ~20 cm | Clearance follows the tape measure within **±1 cm (flat)** and **±2 cm (box edges)**, `valid` ≥ 95 % of the time, the step-ahead flag fires before the box reaches the footprint. EKF local position tracks the tape within ~2 cm and never jumps when markers change. TF-Luna (logged, 20 cm only) agrees within ±6 cm. |
| T3 | **Tethered hover, Loiter mode, over markers** | Battery in, tether, pilot flies | Stable hover at ~0.3–0.5 m, marker position hold drift < 10–20 cm in 30 s, no toilet-bowling, no vibration warnings (`VIBE` < 30 m/s² in the log), learned hover throttle noted (`CTUN.ThH`; `MOT_HOVER_LEARN 2` saves `MOT_THST_HOVER`). |
| T4 | **Guided hover, 20 cm, flat** | `mode: 20cm`, no forward motion (`--course-end-x 0.01`) | NAV_TAKEOFF to 25 cm, then holds 20 cm: **RMSE ≤ 1.5 cm over 20 s**, min ≥ 15 cm, lands by itself. Takeover works (SwC → Loiter: the drone hovers, the pilot has control, the Pi logs "pilot left GUIDED"). |
| T5 | **20 cm, flat run 2 m** | forward 0.2 m/s | RMSE ≤ 2 cm, min ≥ 15 cm, no FLOOR events. |
| T6 | **20 cm, single box 5 → 10 → 15 cm** | one box at a time | Climbs before the box (PRECLIMB), **min ≥ 10 cm (floor)**, back within ±2 cm of 20 cm within 2 s after each edge. |
| T7 | **20 cm, 25° ramp + narrow box** | | Min ≥ 10 cm, no oscillation > ±3 cm on the ramp. |
| T8 | **15 cm, repeat T5–T7** | `mode: 15cm` (stop-climb-go) | Floor 7.5 cm never crossed, stops before every up-step. |
| T9 | **10 cm, flat** | `mode: 10cm` | RMSE ≤ 1.5 cm, min ≥ 5 cm. |
| T10 | **10 cm, boxes + ramp** | full course | **No floor (5 cm) crossing**, stops before every up-step, completes the course. Record the full run on video. |
| T12 | **Below 10 cm: 8 cm only** (only after T10 passes) | `mode: 8cm`; flat → boxes → full course. 6/5 cm failed in ArduCopter SITL with the stereo pipeline in the loop (not re-run with ArUco) (`reports/clearance_limit.md`): do not try them on hardware without a SITL pass first | Measure first from the T9/T10 logs: Pi end-to-end latency **≤ 0.1 s** and ArduCopter vz tracking error σ **≤ 8 cm/s** (`reports/clearance_limit.md` "harsh" case). NAV_TAKEOFF to 15 cm, then the drone descends to 8 cm. No touch, min ≥ half the setpoint, `bias_up` in the log settles within ±2 cm/s. Stop at 8 cm. |
| T11 | **Failure tests** (20 cm mode, over flat floor) | | (a) Cover the camera → hover within 0.5 s, land after 2 s (with no markers there is no position either: the EKF failsafe may land first, `FS_EKF_ACTION 1`). (b) Kill the Pi service → ArduCopter stops and holds within 0.5 s (`GUID_TIMEOUT`), then lands after 2 s without the Pi's heartbeat (`FS_GCS_ENABLE 5`). (c) Switch off the TX → ArduCopter lands (`FS_THR_ENABLE 3`). (d) During the mission's own LAND, flip SwC to Loiter → the Pi stops commanding (event "pilot left LAND"), pilot keeps control. (e) Start with the lens covered → no position, so GUIDED should be refused; if armed anyway, the drone lifts at most to the take-off height (≤ 0.4 m), hovers, lands after 20 s. |

## Data to record for the report
- Per run: mode, terrain, RMSE, min clearance, step recovery times (analyser), video file name.
- Per-terrain RMSE table at 20 / 15 / 10 cm, clearance vs the marker map and the video.
- Battery voltage at the start, flight time.

## Stop rules
- Any touch of a box or the floor: stop, check the logs, don't move to the next step until understood.
- Vision `valid` < 90 % in a run: fix lighting and markers (flat, none missing, spacing ≤ 10 cm) before flying lower.
- Oscillation growing: land, lower `kp` by 25 %, retry.
