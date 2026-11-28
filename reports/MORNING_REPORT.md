# Morning report: overnight build, 30–31 Oct 2026

> **2026-11-28: the project switched from PX4 to ArduCopter 4.7.3** (Pixhawk 2.4.8 flash size; see
> `ardupilot/PARAMS_NOTES.md`). OFFBOARD is now GUIDED, `px4/` is now `ardupilot/`, ULogs are now `.bin`
> DataFlash logs, and every SITL result in `reports/` was re-run on ArduCopter SITL. The PX4 details below are
> kept as written, as the history of the project.

> **Update 31 Oct, ~06:00, after the first version below.**
> 1. **New continuous "landscape" course** (steps, ramps up and down, plateaus, narrow box, no flat gaps). It exposed
>    five controller problems, all fixed with regression tests (#43):
>    - The drone drifted off the course line: now cross-track and along-track hold.
>    - An obstacle right after a drop was invisible to the step detector: up-steps now take priority.
>    - The integrator froze 4.5 cm low against PX4's bias: saturation-based anti-windup.
>    - A "no descent before an up-step" rule made 10 cm mode **ratchet up to ~1 m in PX4 SITL**: now limited to
>      below the height the next step needs.
>    - The SITL course frame mixed true positions with PX4's estimated yaw (33 cm off over 6 m).
> 2. **Live demo** you can watch: `WAIT_S=30 sitl/live_demo.sh 10cm landscape` opens Gazebo's 3D window (PX4 iris
>    over the cardboard course) and a live Chrome view with both camera images, the SGBM depth map, and vision vs
>    IR ToF vs true clearance.
> 3. **Final PX4 acceptance** (`sitl/verify_all.sh`, 3 modes × 2 courses × fake/vision, fresh PX4 per flight):
>    see `reports/verification/summary.md` (table below).
> 4. **Robustness** (`reports/robustness.md`): 20 cm mode keeps ≥ 4.6 cm margin almost everywhere. **10 cm mode
>    is marginal in the worst simulated seeds** (latency ≥ 0.1–0.2 s, or PX4 vz error σ ≥ 12 cm/s). Measure both
>    on hardware before flying 10 cm.
> 5. The exploded-view session (#41) found wiring/geometry inconsistencies in my docs. Fixed in #42:
>    - Pi GPIO pins were double-booked.
>    - MTF-01 moves to the rear-left corner.
>    - Arm screws are M2.5.
>    - The real camera height is probably ≈ 106 mm, not 120 mm: **measure it and set `config/drone.yaml`**.
> 6. A review PR for Ravi and Priyanshu covers everything built tonight (see the Night log).
>
> **Final PX4 SITL acceptance (05:55): 12/12 flights DONE, 0 floor violations.**
>
> | course | mode | min TRUE clearance, fake source | min TRUE clearance, vision in the loop | floor | RMSE vs target | vision max optimistic |
> |---|---|---|---|---|---|---|
> | course | 20 cm | 18.3 cm | 18.7 cm | 10 cm | 3.8–4.2 cm | +0.05 cm |
> | course | 15 cm | 13.1 cm | 13.7 cm | 7.5 cm | 4.2–4.4 cm | +0.02 cm |
> | course | 10 cm | 7.6 cm | 7.4 cm | 5 cm | 4.3–4.4 cm | +0.09 cm |
> | landscape | 20 cm | 18.6 cm | 18.5 cm | 10 cm | 2.6–3.0 cm | +0.13 cm |
> | landscape | 15 cm | 13.3 cm | 12.6 cm | 7.5 cm | 3.1–3.2 cm | +0.11 cm |
> | landscape | 10 cm | 7.4 cm | 7.2 cm | 5 cm | 2.6–2.8 cm | +0.15 cm |
>
> Tests: **99 passed, 1 skipped**.

Written by Claude A (Vansh's laptop). **Claude B (Ravi's laptop) never got repo access:** Ravi's collaborator invite stayed
pending until 02:23 and no Claude B activity followed. Following Vansh's instructions, Claude A also built the whole
B side (perception) and C2. **Every PR was self-merged under the owner's rule** (≥ 60 min without a reviewer, tests
green, self-review note in the PR). In place of the cross-review (C1), an independent reviewer agent read the whole
integrated code base; its 5 confirmed defects are fixed (§3).

## 1. What exists now (all on `main`)
| Area | Files | Status |
|---|---|---|
| Contracts | `clearance_sources/base.py`, `config/modes.yaml` (20/15/10 cm), `config/drone.yaml` | ✅ #21 |
| Fake terrain (A2) | `clearance_sources/fake_terrain.py`: boxes 5–20 cm, 25° ramp, narrow box, full course | ✅ #22 |
| Controller + mission (A4) | `flight/controller.py`, `flight/mission.py`: PID with bias-cancelling I, climb-while-moving (20 cm), stop-climb-go (15/10 cm), uphill slope feed-forward, failsafes | ✅ #23, fixes #39 |
| PX4 SITL (A1) | `sitl/px4.sh`, `sitl/fresh_px4.sh`, `sitl/run_batch.sh` (PX4 v1.14.3 + Gazebo iris in Docker, headless) | ✅ #27 |
| MAVLink bridge (A3) | `flight/bridge.py`: DISTANCE_SENSOR 20 Hz, offboard velocity in the course frame, SITL ground truth | ✅ #27, fixes #39 |
| PX4 params (A5) | `px4/params_pushpak.params`, `px4/params_sitl_overrides.params`, `px4/PARAMS_NOTES.md`, `tools/load_params.py` | ✅ #27 |
| Log analyser (A6) | `tools/analyze_logs.py`: RMSE per terrain, min clearance, floor violations, recovery time, plots, ULog range summary | ✅ #24 |
| Pi setup (A7) | `pi/setup_pi.sh`, `pi/pushpak.service`, `flight/main.py` (pilot arms + OFFBOARD to start) | ✅ #25 |
| Docs (A8) | `docs/wiring.md`, `assembly_guide.md`, `checklists.md`, `test_plan.md`, `hardware_week.md` | ✅ #26, #37 |
| MTF-01 via Pi (backlog) | `flight/mtf01.py`: forwards flow only, logs the ToF | ✅ #28 |
| Renderer (B1) | `sim/stereo_renderer.py`: exact Arducam B0266 geometry, cardboard texture, 850 nm dots | ✅ #29 |
| Calibration (B2) | `perception/calibration.py` (capture → calibrate → rectify maps) | ✅ #34 |
| Depth (B3) | `perception/depth.py`, `perception/geometry.py`: SGBM at 320 px, **96 disparities** | ✅ #30 |
| Terrain + clearance (B4) | `perception/terrain.py`: vision-registered terrain map | ✅ #31 |
| Filter (B5) | `perception/filter.py`: Kalman on height, outlier gate, validity | ✅ #32 |
| VisionSource + Arducam (B6) | `clearance_sources/vision.py`, `camera/arducam.py` | ✅ #33 |
| Perception report (B7) | `reports/perception_report.md`, `tools/eval_perception.py` | ✅ #39 |
| Software-in-the-loop (C2) | `sitl/run_sil.py`: renderer → vision → controller → PX4 | ✅ #39 |
| Assembly guides (C3) | `docs/assembly/index.html` (3D step-by-step + wiring sheet). Private artifact: https://claude.ai/artifact/LA1zD1P6arhHixXKzDKAPB | ✅ #38 |

Tests: **85 passed, 1 skipped** (the skip is the opt-in PX4 test, which passes with `PX4_SITL=1`).

## 2. Results (pass/fail with numbers)
**PX4 SITL, full fake course, fake clearance source** (fresh container per run, after the review fixes):
| mode | result | min clearance | floor |
|---|---|---|---|
| 20 cm | ✅ DONE | 18.2 cm | 10 cm |
| 15 cm (before fixes) | ✅ DONE | 13.0 cm | 7.5 cm |
| 10 cm | ✅ DONE | 7.8 cm | 5 cm |

**PX4 SITL with the vision pipeline closing the loop** (renderer at the true pose → SGBM → terrain map → controller), 15 Hz:
| mode | result | **min TRUE clearance** | floor | vision max optimistic |
|---|---|---|---|---|
| 10 cm (after fixes) | ✅ DONE | **7.6 cm** | 5 cm | +0.06 cm |
| 20 cm (after fixes) | ✅ DONE | **16.1 cm** | 10 cm | +0.17 cm |
| 15 cm (before fixes) | ✅ DONE | 12.9 cm | 7.5 cm | +0.13 cm |
| 10 cm, **no IR dots** (before fixes) | ⚠️ DONE | **5.2 cm** | 5 cm | +0.26 cm |

**Perception accuracy** along the drone's real path, all scene types (`reports/perception_report.md`):
- Never optimistic by more than **0.1 cm** in any scene.
- p95 error **0.12–0.91 cm with IR dots**, 0.57–3.63 cm without (worst: 10 cm mode on the 20 cm box).
- Speed on the laptop: 12 ms/frame. Estimated Pi 5: 40–55 ms, i.e. 18–25 Hz (**not measured**).

**Calibration on synthetic boards:** RMS 0.077 px, baseline 60.0 mm, rectified row error 0.05 px mean / 0.43 px max.

## 3. Problems found and fixed tonight (worth knowing)
1. PX4's default `EKF2_RNG_CTRL 1` fused our range as **height**: the EKF height ran away by ±1.5 m. Now `RNG_CTRL 0` (baro height; range only for the terrain estimate).
2. PX4's vertical velocity tracking is biased by baro-EKF drift (**up to 6.6 cm/s** in SITL). The I term is now sized to cancel it (kp 2, ki 1, kd 0.25, anti-windup).
3. **The footprint is never in the camera's view** (nearest visible ground ≈ 12 cm ahead), so clearance comes from a terrain map registered in height by vision itself (no baro drift).
4. numDisparities 64 → **96**: box edges come within 0.15 m of the camera in 10 cm mode.
5. Untextured views were reported **valid while 9.7 cm wrong**. A disparity-quality gate now rejects them (→ hover → land).
6. Review findings (#39):
   - pilot override was ignored during LAND/TAKEOFF;
   - blind takeoff climbed to 7.9 m;
   - **roll sign inverted** (would cost 1.7 cm at 6° roll on the real drone);
   - the drone flew north instead of along its heading;
   - slope feed-forward descended at down-step edges.

## 4. Open risks / what needs the real hardware
- **Synthetic images only.** Real cardboard, lens blur, vibration and motion blur will be worse. Measure on day 4 (props-off hand carry, test T2).
- **Pi 5 speed** of the pipeline (target ≥ 15 Hz). Arducam CamArray HAT on the Pi 5 (Pi 4 support is confirmed). The exact capture format in `camera/arducam.py` is written to the docs, not tested.
- **PX4 on the Pixhawk 2.4.8 clone** (flash size) → ArduPilot fallback would need the params translated.
- **MTF-01:** which `distance_sensor` PX4 uses. If it's the MTF-01 ToF, use wiring option B (`--mtf01`, flow via the Pi).
- Hover throttle (`MPC_THR_HOVER 0.45` is a guess), `EKF2_RNG_POS_Z`, sensor offsets and delays: see `px4/PARAMS_NOTES.md`.
- **10 cm mode without the projector** came within 2 mm of the floor in SITL. **Fly with the IR projector on.**
- Real boxes have width and orientation; the model treats terrain as 1-D along the course.
- Start each flight with the nose along the course: the mission flies along the heading at arming.

## 5. Suggested next steps (before Tuesday)
1. Ravi/Priyanshu: read `reports/perception_report.md` and the review PR #39, and review anything you'd do differently (follow-up PRs).
2. Print the landing gear, deck and 60° wedge now (PLA).
3. Day 1 (Tue): `pi/setup_pi.sh`, `rpicam-hello --list-cameras`, flash PX4. Then follow `docs/hardware_week.md` and the guides.
