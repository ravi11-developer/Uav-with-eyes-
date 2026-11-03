# Test plan (hardware week)

Order: **bench → props-off → tethered hover → 20 cm → 15 cm → 10 cm**, each over flat ground first, then boxes, then the ramp.
Advance only when the current step passes. Every flight uses the checklists (`docs/checklists.md`) and produces
a Pi CSV + a PX4 ULog, analysed with `tools/analyze_logs.py`. Ground truth: phone on a tripod, side view against a
wall tape measure (+ the optional Sharp sensor).

The pass numbers come from the simulation (PX4 SITL + fake terrain, `reports/`) with margin for real-world noise.

| # | Test | Setup | Pass criteria |
|---|---|---|---|
| T0 | **Bench, no props** | Pixhawk + Pi + cameras on the bench | PX4 boots, params load (`tools/load_params --check-only`: only expected mismatches), DISTANCE_SENSOR ≥ 10 Hz in QGC, kill switch and mode switch work, motors spin the right way (QGC motor test). |
| T1 | **Camera check** | Pi only | `rpicam-still` shows both views in sync, focus locked at 30 cm, calibration RMS < 0.5 px (B2), clearance from a static board at 20 cm within ±1 cm. |
| T2 | **Props-off hand carry** | Whole drone, props off, carried by hand over flat floor and a box | Vision clearance follows the tape measure within **±1 cm (flat)** and **±2 cm (box edges)**, `valid` ≥ 95 % of the time, the step-ahead flag fires before the box reaches the footprint. MTF-01 ToF (logged) agrees within ±2 cm on flat floor. |
| T3 | **Tethered hover, Position mode** | Props on, tether, pilot flies | Stable hover at ~0.5 m, flow position hold drift < 10 cm in 30 s, no vibration warnings, `hover_thrust_estimate` noted (update `MPC_THR_HOVER`). |
| T4 | **Offboard hover, 20 cm, flat** | `mode: 20cm`, no forward motion (`--course-end-x 0.01`, or hold the RC) | Takes off, holds 20 cm: **RMSE ≤ 1.5 cm over 20 s**, min ≥ 15 cm, lands by itself. RC override works (move a stick → pilot has control). |
| T5 | **20 cm, flat run 2 m** | forward 0.2 m/s | RMSE ≤ 2 cm, min ≥ 15 cm, no FLOOR events. |
| T6 | **20 cm, single box 5 → 10 → 15 cm** | one box at a time | Climbs before the box (PRECLIMB), **min ≥ 10 cm (floor)**, back within ±2 cm of 20 cm within 2 s after each edge. |
| T7 | **20 cm, 25° ramp + narrow box** | | Min ≥ 10 cm, no oscillation > ±3 cm on the ramp. |
| T8 | **15 cm, repeat T5–T7** | `mode: 15cm` (stop-climb-go) | Floor 7.5 cm never crossed, stops before every up-step. |
| T9 | **10 cm, flat** | `mode: 10cm` | RMSE ≤ 1.5 cm, min ≥ 5 cm. |
| T10 | **10 cm, boxes + ramp** | full course | **No floor (5 cm) crossing**, stops before every up-step, completes the course. Record the full run on video. |
| T12 | **Below 10 cm: 8 → 6 → 5 cm** (only after T10 passes) | `mode: 8cm`, then `6cm`, then `5cm`; flat → boxes → full course | Measure first from the T9/T10 logs: Pi end-to-end latency **≤ 0.1 s** and PX4 vz tracking error σ **≤ 8 cm/s** (`reports/clearance_limit.md` "harsh" case). The drone hovers ~2 s at 8 cm after lift-off (bias observer settling), then descends. No touch, min ≥ half the setpoint, `bias_up` in the log settles within ±2 cm/s. Stop at the lowest mode that passes; **do not try below 5 cm** (4 cm touched in the harsh simulation). |
| T11 | **Failure tests** (20 cm mode, over flat floor) | | (a) Cover the cameras → hover within 0.5 s, land after 2 s. (b) Kill the Pi service → PX4 holds (COM_OBL_RC_ACT) within 0.5 s. (c) Switch off the TX → PX4 lands. (d) During the mission's own LAND, flip SwC to Position → the Pi stops commanding (event "pilot left LAND"), pilot keeps control. (e) Start with the lens covered → the drone lifts at most ~0.4 m, hovers, lands after 20 s. |

## Data to record for the report
- Per run: mode, terrain, RMSE, min clearance, step recovery times (analyser), video file name.
- Per-terrain RMSE table at 20 / 15 / 10 cm, plain cardboard vs IR dots.
- Battery voltage at the start, flight time.

## Stop rules
- Any touch of a box or the floor: stop, check the logs, don't move to the next step until understood.
- Vision `valid` < 90 % in a run: fix lighting/texture/projector before flying lower.
- Oscillation growing: land, lower `kp` by 25 %, retry.
