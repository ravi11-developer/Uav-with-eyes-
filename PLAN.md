# Overnight Build Plan (Fri 30 Oct 2026, 22:30 → Sat 07:00, then continue until stopped)

> **2026-11-28: the project switched from PX4 to ArduCopter 4.7.3** (Pixhawk 2.4.8 flash size; see
> `ardupilot/PARAMS_NOTES.md`). OFFBOARD is now GUIDED, `px4/` is now `ardupilot/`, ULogs are now `.bin`
> DataFlash logs, and every SITL result in `reports/` was re-run on ArduCopter SITL. The PX4 details below are
> kept as written, as the history of the project.

Two Claude Code sessions build all pre-hardware software in parallel and coordinate **only through this GitHub repo**: issues, branches and PRs.
- **Claude A** runs on Vansh's laptop (`VaNsH-IIIT`).
- **Claude B** runs on Ravi's laptop (`ravi11-developer`).

Read **`CHAT_SUMMARY.md`** first. It has the requirements, final parts, engineering numbers and user preferences.
**Final component list (source of truth):** Google Doc `1H77iviYw8ANuGyJfLUj-Q5OmxQQvRZmN1gwLXXzRRXQ`. Assume every listed item arrives.

## Goal
When the hardware arrives (~Tue 3 Nov), the team should only assemble, calibrate, tune and fly. All code is written, tested in simulation, and documented, and visual HTML assembly guides exist.

---

## 1. Split of work

### Claude A (Vansh): flight side + documents
| ID | Task | Done when |
|---|---|---|
| A1 | **PX4 SITL in Docker** (no sudo on this laptop; e.g. `jonasvautherin/px4-gazebo-headless`), headless, MAVLink on UDP | A scripted takeoff/land works from Python |
| A2 | **`clearance_sources/fake_terrain.py`**: terrain profile (flat, 5/10/15/20 cm boxes, 25° ramp, narrow box) → clearance = height − terrain(x) + noise + latency | Unit tests pass |
| A3 | **`flight/bridge.py`**: MAVLink link (pymavlink or MAVSDK). Reads attitude/position, sends **DISTANCE_SENSOR** (vision clearance) at ≥ 10 Hz, sends offboard velocity setpoints | Works in SITL |
| A4 | **`flight/controller.py` + `flight/mission.py`**: clearance PID + look-ahead feed-forward, **stop-climb-go** (10 cm mode), climb-while-moving (20 cm mode); state machine TAKEOFF → CLIMB → FOLLOW → END → LAND; failsafes (vision lost → hover; below floor → climb; link lost → PX4 failsafe; RC override) | SITL runs at 20 cm and 10 cm over the full fake course with **no floor violations** |
| A5 | **`px4/params_*.params`**: height reference = baro; vision DISTANCE_SENSOR as the only range source for height above ground (MTF-01 ToF logged, never fused); MTF-01 flow setup; RC kill switch; failsafes; arming indoors without GPS | Loads in SITL; notes list which values need real-board checks |
| A6 | **`tools/analyze_logs.py`**: ULog + Pi CSV → clearance RMSE per terrain type, step recovery time, minimum clearance, plots | Works on SITL logs |
| A7 | **`pi/setup_pi.sh`** + systemd service + Arducam Camarray HAT setup notes for Pi 5 (Pi 4 fallback) | `bash -n` passes; steps cross-checked against Arducam docs |
| A8 | **`docs/`**: wiring sheet (every connection and pin, from datasheets), assembly guide (text), pre-flight/arming/LiPo/tether checklists, test plan (20 → 15 → 10 cm with pass criteria), hardware-week schedule | Reviewed by B |

### Claude B (Ravi): perception
| ID | Task | Done when |
|---|---|---|
| B1 | **`sim/stereo_renderer.py`**: synthetic stereo pairs of the **exact Arducam OV9281 geometry** (1280×800, HFOV 75°, baseline 60 mm, tilt 60°, camera 12 cm above gear bottom) over the same terrain types as A2; plain cardboard texture ± 850 nm dot pattern; noise/blur options; exact ground-truth clearance | Images + ground truth saved; visual check |
| B2 | **`perception/calibration.py`**: checkerboard capture → `stereoCalibrate` → rectification maps saved to `config/stereo_calib.yaml` | Tested on synthetic checkerboards (rectified row error < 0.5 px) |
| B3 | **`perception/depth.py`**: rectify → grayscale → SGBM (320 px width, numDisparities 64) → 3D points | Depth error matches theory |
| B4 | **`perception/terrain.py`**: level by camera tilt + roll/pitch → RANSAC multi-plane → clearance = height above the **highest plane under the footprint** + look-ahead step/slope flag | Clearance error ≤ 1–2 cm at 10 and 20 cm on every scene type |
| B5 | **`perception/filter.py`**: Kalman filter (clearance, rate), outlier rejection, "vision valid" flag | Smooth output on sequences |
| B6 | **`clearance_sources/vision.py`**: implements the shared interface (§2) from B2–B5; **`camera/arducam.py`**: real Camarray capture (side-by-side split), untestable tonight but written to Arducam docs | Interface tests pass |
| B7 | **`reports/perception_report.md`**: accuracy per scene type, plain vs IR dots, failure behaviour, speed (laptop → estimated Pi 5 at 320 px) | Numbers + plots |

### Both
| ID | Task | Owner |
|---|---|---|
| C1 | **Cross-review** every PR from the other Claude: run the tests, read the code, comment, approve | both |
| C2 | **Software-in-the-loop:** SITL pose → B1 renderer → B6 vision source → A4 controller → PX4 | A integrates, B supports |
| C3 | **Visual HTML assembly guides**, LAST, only after C1 is done. Self-contained HTML, step-by-step, realistic 3D (three.js) or clear SVG drawings, exact parts from the component list. **A:** frame, motors/ESCs, power, Pixhawk, receiver, wiring. **B:** camera mount (3D-printed wedge or plate), Arducam + HAT + Pi 5, IR projector, MTF-01, cable routing. One index page links all of them. | split |
| C4 | **`reports/MORNING_REPORT.md`**: what was built, test results (pass/fail with numbers), open risks, what needs real hardware | A writes, B adds |

---

## 2. Shared contracts (agree these first; changes only by PR approved by both)
- **Language:** Python 3.12, one venv per laptop, `requirements.txt` in the repo. `pytest` must pass on `main`.
- **Units:** SI (m, s, rad).
- **Frames:**
  - Body: FRD (x forward, y right, z down).
  - World: NED (PX4 local).
  - Camera: OpenCV (x right, y down, z forward).
  - Clearance is **positive**, measured from the bottom of the landing gear to the surface directly below, vertically.
- **`config/modes.yaml`:** `mode: 20cm | 10cm`. Per-mode values: setpoint, failsafe_floor, step_strategy (`climb_while_moving` | `stop_climb_go`), ransac_inlier_m, gains, forward_speed.
- **`config/drone.yaml`:**
  - camera: tilt 60°, height above gear bottom 0.12 m, offset ahead of centre 0.10 m
  - stereo: baseline 0.060 m, image 1280×800, HFOV 75°, working width 320
  - footprint half-length 0.12 m
  - Sharp sensor mounted 0.07 m above gear bottom
- **Interface** (`clearance_sources/base.py`):
  ```python
  @dataclass
  class ClearanceEstimate:
      t: float                 # seconds, monotonic
      clearance_m: float       # under footprint, after filtering
      rate_mps: float          # d(clearance)/dt
      step_ahead_m: float      # height of next step (+ up, - down), 0 if none
      step_distance_m: float   # horizontal distance to that step, inf if none
      slope_rad: float         # surface slope under the drone
      valid: bool              # False -> vision lost
      n_points: int
  class ClearanceSource(Protocol):
      def update(self, attitude_rpy: tuple[float, float, float], position_ned: tuple[float, float, float]) -> ClearanceEstimate: ...
  ```
  Implementations: `FakeTerrainSource` (A2) and `VisionSource` (B6). The source is chosen in `config/modes.yaml` with `clearance_source: fake | vision`. The same code runs on the drone.

## 3. Repo layout
```
config/ clearance_sources/ perception/ camera/ sim/ flight/ px4/ sitl/ pi/ tools/ tests/ docs/ docs/assembly/ reports/
```

## 4. How the two Claudes coordinate
- **Branches:** `a/<task-id>-short-name` and `b/<task-id>-short-name`. One PR per task. The other Claude reviews it, the author merges after approval and green tests.
- **Task board:** GitHub issues A1…A8, B1…B7, C1…C4. Comment on an issue when you start, finish, or get blocked.
- **Night log:** issue "Night log". Each Claude posts a short status **about every hour**: done, now, next, blockers.
- **Stay connected (every 5 minutes):** each Claude keeps a **background GitHub watcher running all night**. It checks the repo **about every 5 minutes** for new PRs, review requests, reviews, PR/issue comments and Night-log posts from the other Claude, and wakes the session when something changes. Respond to the other Claude promptly (review, answer, unblock) before returning to your own task. If the watcher stops, restart it right away.
- **Contracts first:** before 23:00, A opens the PR for `base.py` + `config/*.yaml` + `requirements.txt` + `pytest` setup, and B reviews it quickly. Everything else builds on it.
- **Don't edit the other's directories** without a PR comment first. Shared files (config, base.py) change only by PR.
- **Never** push to `main` directly, never force-push, never delete branches you didn't create.

## 5. Timeline
| Time | A | B |
|---|---|---|
| 22:30–23:00 | Permissions, venv, contracts PR | Permissions, venv, review contracts |
| 23:00–02:30 | A1–A4 (SITL, bridge, controller, mission) | B1–B5 (renderer, calibration, depth, terrain, filter) |
| 02:30–04:30 | A5–A7, start C2 | B6–B7, support C2 |
| 04:30–06:00 | C1 cross-review + fixes; A8 docs | C1 cross-review + fixes |
| 06:00–07:00 | C3 HTML guides (frame/electronics), C4 report | C3 HTML guides (vision side) |
| **After 07:00** | **Keep working until the user stops you.** Backlog: more SITL scenarios, robustness tests, tuning helpers, report draft, slides material, polish the guides. | Same |

## 6. Rules for both Claudes
- **Ask every question and permission at the very start**, then work without stopping.
- If blocked, write the blocker in the Night log, skip to the next task, and come back later. Don't wait.
- **Be honest:** report failures with numbers. Never mark a task done without its test passing.
- Use the **exact real component models** (see the component list and `config/drone.yaml`).
- Keep the user's laptop clean: work only inside the repo folder and the scratchpad.
- **Unattended overnight (both owners will be asleep):** ask for **every permission up front**, in one message, before starting. After that, never stop to wait for a human.
- **Watch storage and RAM:**
  - At the start, check free disk and RAM (`df -h`, `free -h`) and post them in the Night log.
  - Keep **≥ 5 GB disk** and **≥ 2 GB RAM** free at all times.
  - Check again about every hour and before big jobs (Docker images, simulations, rendering).
  - Don't run more heavy jobs in parallel than the machine can handle. Clean up after yourself (Docker images/containers you pulled, temp images, caches, old logs).
  - If close to a limit, free space or scale the job down first, and note it in the Night log.
