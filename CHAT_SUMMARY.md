# Project 3: Chat Summary (handoff for a new chat)

> **2026-12-01: the sensing changed again.** The drone now uses a **Raspberry Pi 4 Model B** and **one OV9281** board
> of the B0266 kit reading **ArUco markers** glued on the terrain, for both the clearance and the horizontal position
> (`VISION_POSITION_ESTIMATE`). No CamArray HAT, no Pi 5, no IR projector, no MTF-01 (not available); a TF-Luna is
> logged only. Current design: `Debug/Indoor_Autonomy_ArUco.md`. The stereo plan below is history (the code is kept).

> **2026-11-28: the project switched from PX4 to ArduCopter 4.7.3** (Pixhawk 2.4.8 flash size; see
> `ardupilot/PARAMS_NOTES.md`). OFFBOARD is now GUIDED, `px4/` is now `ardupilot/`, ULogs are now `.bin`
> DataFlash logs, and every SITL result in `reports/` was re-run on ArduCopter SITL. The PX4 details below are
> kept as written, as the history of the project.

Written 2026-10-30 at the end of a long planning chat. It records everything important that was decided, so a new chat can continue from here.

---

## 1. The project
- **Course:** EC4.402 (Introduction to UAV Design), IIIT Hyderabad. **Project 3: Vision-Based Terrain Clearance Control** (brief: `problem-statement/course_project_problems_description.pdf`, page 7).
- **Brief summary:** fly fully autonomously over a cardboard terrain course (boxes of different heights, widths, orientations, slopes) while keeping a roughly constant **terrain-relative clearance**. Vision must be the primary way the clearance is measured. A downward ToF, LiDAR or ultrasonic sensor may **not** be the primary terrain-distance measurement. Other sensors are allowed for general state estimation.
- **Brief deliverables:** a vision system; terrain detection and estimation; clearance estimation; a state-estimation system; a terrain-clearance controller; autonomous navigation; measured clearance-tracking error. Common deliverables: a prototype, flight logs and data, and a technical report.
- **Team:** "Pushpak Vimaan". **Vansh** (the user) owned State Estimation + Terrain Estimation in the presentation. Ravi did stereo vision, Priyanshu did autonomy/mission. The team repo is owned by `ravi11-developer`.

## 2. How the requirements changed
1. **Original plan (presentation, ~Oct 27):** 0.4–0.5 m clearance; passive grayscale stereo; RANSAC planes; PID; PX4 + MAVSDK; Pi 5; budget ~₹20k; no IR projector.
2. **Current requirements (from ~Oct 28):**
   - An **IR projector / IR depth is now allowed**.
   - **Target clearance: 10 cm, starting at 20 cm**, on the same hardware with only code changes.
   - **Speed doesn't matter**; slow flight is fine.
   - Budget **≤ ₹10k** for purchases. The lab is expected to provide the base drone.
   - The team wants **minimal hardware effort**: ready-made parts, simple assembly. They want to focus on software, assembly and testing.
   - The hardware arrives about **Tuesday, Nov 3, 2026**, with **about 1 week** to assemble and test.

## 3. FINAL component list (ordered; assume every item arrives, don't question availability)
Source: Google Doc "Final_Component_Pushpak_Vimaan", id `1H77iviYw8ANuGyJfLUj-Q5OmxQQvRZmN1gwLXXzRRXQ`.
- **Drone:**
  - 450-class frame (course-provided)
  - tall landing gear ~12 cm with rounded skids (3D-printed)
  - Pixhawk 2.4.8 running PX4
  - 4× 2212 1000KV motors, 4× 30 A ESCs, 10×4.5″ props
  - 2× 3S 3300 mAh 25C LiPo + balance charger
  - FlySky FS-i6X
  - M3 and M4 screws/nuts (25 mm and 10 mm)
  - PLA filament
- **Vision:**
  - **Arducam 1MP×2 OV9281 stereo kit (B0266)**: already available
  - 850 nm Class 1 IR dot projector
  - longer CSI cable
- **Computer:** Raspberry Pi 5 (8 GB; Arducam lists the Pi 4 as supported), active cooler + 64 GB microSD, 5 V 5 A UBEC.
- **State estimation / ground truth:** MicoAir **MTF-01** (optical flow for position hold; its ToF is **logged only, never used for control**); optional **Sharp GP2Y0A41SK0F** (4–30 cm) as extra ground truth if the TA allows.
- **Crash spares:**
  - props (8–12)
  - 1–2 motors, 1 ESC
  - 2 frame arms
  - 2 sets of landing gear
  - a cloned spare microSD
  - 1 LiPo
  - zip ties, tape, screws, heat-shrink
- **Safety:** tether line, LiPo-safe bag.

## 4. Key engineering conclusions
**Geometry (both modes on the same hardware):**
- The camera is mounted ~12 cm above the bottom of the landing gear, tilted **60° below horizontal**. The camera height above the surface is then ~22 cm (10 cm mode) and ~32 cm (20 cm mode).
- Viewing distances: 22 → 25 → 39 cm (10 cm mode) and 32 → 37 → 57 cm (20 cm mode). The view reaches ~32 cm and ~47 cm ahead respectively.
- At 320 px width (f ≈ 208 px, B = 60 mm), use SGBM **numDisparities = 64**, giving a minimum range of ~19.5 cm (use 128 at 640 px).
- Depth step at the view centre: ~5 mm (10 cm mode) and ~11 mm (20 cm mode); about 1–3 mm after plane fitting.
- **Focus the M12 lenses at ~30 cm.** The depth of field is then roughly 18–84 cm, which covers both modes. Lock the focus.
- Props sit ~30–40 cm above the surface, so ground effect is ≤ ~1%.
- If the Sharp sensor is used, mount it **lower (on the landing gear, 6–8 cm up)**, because at 20 cm mode the frame position is beyond its 30 cm limit.

**Code differences between modes** (put them in one config switch):
| Setting | 20 cm mode | 10 cm mode |
|---|---|---|
| Clearance setpoint | 20 cm | 10 cm |
| Failsafe floor | ~10 cm | ~5 cm |
| Steps | Climb while moving | **Stop → climb → go** |
| RANSAC tolerance | Slightly looser | Tighter |
| Gains | Tune | Recheck |

**Test order:** 20 → 15 → 10 cm.

**Physical lower limit:** about 5 cm, set by height wobble, not by the sensors.

**Arducam kit facts:**
- **Two separate boards**, 40 × 40 mm each; M12 lens Φ14 × 15.6 mm
- HFOV 75°, no IR-cut filter, focus range 30 cm–∞ (adjust by hand)
- Hardware-synchronised; Camarray HAT 65 × 55 mm
- **The board mounting-hole spacing and connector position are still UNKNOWN.** Measure them, or send a photo with a ruler.

**Cables in the Arducam kit:**
- 2 × 150 mm, 22-pin to 22-pin (camera → HAT)
- 300 mm, 22-pin to 22-pin (HAT → **Pi 5**)
- 300 mm and 73 mm, 15-pin to 22-pin (for a Pi 4)
- The 150 mm camera cables are probably too short, so get ~30 cm 22-pin to 22-pin cables.

**Risks to check on hardware day 1:**
- Arducam HAT on the Pi 5 (Pi 4 support is confirmed)
- whether PX4 fits on the Pixhawk 2.4.8 clone (flash size); ArduPilot is the fallback
- MTF-01 behaviour
- real cardboard texture and how much the projector helps
- vibration

**PX4 configuration rule:** height reference = barometer. Only the **vision distance** may be used as the height-above-ground source, so the MTF-01's own ToF must not feed the EKF. RC kill switch and failsafes are required.

**Small items not on the list:** a Pi ↔ Pixhawk cable (DF13 6-pin to jumpers, or micro-USB), 8× M2.5 standoffs for the two boards (the kit has 4), the Pixhawk power module (usually included), and UBEC wiring (solder, or an XT60 Y-splitter). The user said to assume all listed items will arrive.

**Ideas rejected:**
- Galaxy Note 8 as the onboard computer: no CSI port and needs Android app work. Use the phone **on a tripod as a side-view ground-truth and demo camera**, against a tape measure on the wall.
- A RealSense camera: too expensive, and its minimum range is too large.
- The Sharp GP2Y0A21: its readings are ambiguous below 10 cm.

**Camera mount options discussed:**
1. A ball head + a plate with holes, or a ready-made cheese plate (1/4″ threads) + a super clamp (no drilling).
2. A fixed bent aluminium strip.
3. **A 3D-printed one-piece 60° wedge** with pockets for the boards (STLs exist in `~/UAV-junk/camera-mount/`). Boards are held with VHB tape or glue until their hole spacing is known.

**Simulation vs real hardware:**
- ~80–90% of pre-hardware software carries over: the perception code, calibration script, mission/failsafes, MAVLink bridge, PX4 parameter file, Pi setup script, log analyser and documents.
- Redone or tuned on hardware: real calibration, focus, SGBM/RANSAC/Kalman numbers, PID gains, Pi frame rate, the Arducam capture module, and MTF-01 setup.

## 5. Pre-hardware plan (proposed, NOT started; the user said "don't start until I say so")
Laptop + Claude Code only, in priority order:
1. **Perception pipeline**, tested on simulated stereo images of the exact Arducam geometry (60 mm baseline, 60° tilt, 22–32 cm, boxes, ramps, plain cardboard ± IR dots): calibration script (test on OpenCV samples or simulated checkerboards); SGBM → levelling → RANSAC → clearance (highest surface under the footprint + look-ahead step flag) → Kalman filter; one 10/20 cm mode switch; accuracy and speed report.
2. **PX4 SITL in Docker** (no sudo; e.g. `jonasvautherin/px4-gazebo-headless`) with **fake terrain in the script** (no Gazebo box world needed). MAVLink bridge sending clearance as DISTANCE_SENSOR; our own clearance controller (offboard velocity, PID + feed-forward, stop-climb-go); mission and failsafes. Test at 20 cm and 10 cm.
3. A **PX4 parameter file**; a **Pi setup script**; **log analyser** (RMSE per terrain); documents (wiring sheet from datasheets, assembly guide, checklists, test plan, hardware-week schedule).
4. Optional: a full software-in-the-loop run.
5. **LAST, after everything is verified:** **visual HTML assembly guides** showing how to assemble everything step by step. The user explicitly wants these.

Design choice for the code: config switches for `source: simulated | real camera` and `clearance source: fake terrain | vision`, so the same code runs on the drone.

**Hardware week (proposed):**
- Day 1: Pi setup + frame build.
- Days 2–3: drone build, firmware + parameters, tethered manual hover.
- Day 4: camera + Pi fitted; props-off hand-carry check of the clearance reading.
- Days 5–6: 20 → 15 → 10 cm tethered flights, then boxes and the ramp.
- Day 7: buffer, logs, video.

## 6. Environment facts (this laptop)
- Ubuntu 24.04, 16 cores, 23 GB RAM, ~41 GB free disk. **No sudo** (password required). **Docker works.** No cmake, ninja or pip3 system-wide. Python 3.12. gcc and make are available.
- `gh` is logged in as **VaNsH-IIIT**.
- The NVIDIA driver isn't working, so rendering uses the CPU (Chrome headless with `--use-angle=swiftshader` works for WebGL screenshots).
- Python packages must go in a venv. `python3 -m venv` needs `--without-pip` plus get-pip.py.

## 7. Where things are
- `~/UAV-Project/`: **only** `problem-statement/` + this file. The user wants it kept clean.
- `~/UAV-junk/` (archived earlier work):
  - `camera-mount/`: printable wedge STLs (Arducam 2×40 mm and Waveshare IMX219-83), `make_camera_mount.py`, preview, and the 3D exploded-view HTML of the ball-head + plate mount, which the user loved.
  - `docs/`: the 10 cm plan, full parts list, old 0.4 m-plan docs, `terrain-sim.html` (an interactive simulator the user loved).
  - `figures/`: drone build-layout diagram, old terrain diagrams.
  - `team-files/`: `final.pdf`, `UAV_PROJECT.pdf`, the deck PDF, the components .docx.
- **GitHub:** `github.com/ravi11-developer/Uav-with-eyes-`. **PR #1** (README + 10 cm plan, ArduPilot-flavoured) is open. The user later said **"don't add to GitHub"**, so keep work local unless told otherwise.
- **Canva team deck:** `DAHZI2XD_g8`. Vansh's slides are State Estimation and Terrain Estimation. A controller strip was merged into the "Mission, Control & Failsafes" slide.
- **Artifacts:** Terrain Clearance Simulator `https://claude.ai/artifact/6neu3ZzUxgPSPHYFv2V3GZ` (private; also in `~/UAV-junk/docs/terrain-sim.html`) and the stereo photo-setup page `https://claude.ai/artifact/W7fnXaDp9Ls9rFTHCgbwtC`.

## 8. How the user likes to work
- **Don't start work until the user says so.** Ask before big or long tasks.
- Prefers **short, direct answers**, minimal hardware effort, and ready-made parts.
- Likes **visual explanations**: diagrams, 3D renders, interactive HTML.
- Wants the **exact real component models** used in any simulation or design.
- Keep things **local** (no GitHub push) unless asked.
- If working overnight unattended, the user must turn on auto-approve and keep the laptop on.

## 9. Open questions
1. Arducam board hole spacing, hole size and connector position (photo with a ruler).
2. PX4 vs ArduPilot on the actual Pixhawk 2.4.8 clone.
3. Whether the TA allows the Sharp sensor as ground truth.
4. Whether to push future work to GitHub.

## 10. Overnight work (set up 2026-10-30, ~22:30)
- **Repo:** `github.com/VaNsH-IIIT/pushpak-vimaan-terrain-clearance` (private). Collaborator invited: **`ravi11-developer` (Ravi)**. The local clone is `~/UAV-Project`.
- **Plan (done, file removed 2026-12-01; see git history):** `PLAN.md`. Two Claude Code sessions work through GitHub issues and PRs. **Claude A** (Vansh's laptop) does the flight side + documents; **Claude B** (Ravi's laptop) does perception. Visual HTML assembly guides come last. Work runs until 07:00 and **continues after 07:00 until the user stops it**.
- The user has authorised working in this repo (branches, PRs, issues). Never push directly to `main`.
