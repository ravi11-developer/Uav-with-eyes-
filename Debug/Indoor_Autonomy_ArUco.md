# Indoor autonomous flight with ArUco markers: is it feasible, and what it needs

Written 2026-12-01 for the Pushpak Vimaan team (Project 3, Vision-Based Terrain Clearance).
Covers: an indoor cardboard course **≤ 3 m long** with **ArUco markers glued on top**, read by **one camera** to
measure clearance. The drone already flies well by RC in AltHold.

**Decided by the team (2026-12-01):**

- Companion computer: **Raspberry Pi 4 Model B**
- Camera: **monocular, one OV9281 board from the Arducam B0266 kit**
- **Markers on the terrain are allowed**
- Camera mount angle: not decided yet. §4 compares the options and **recommends 45° down, turned 90° (portrait)**.
- **No MTF-01 optical flow. The only extra sensor is a Benewake TF-Luna** (single-point LiDAR). §0 below says what that changes.

**Status (later on 2026-12-01): the software items of §6.2 are written** and flown in ArduCopter SITL (§8b):
ExtNav parameters (`ardupilot/params_pushpak.parm`), marker-position code (`flight/marker_position.py`), single-camera
capture (`camera/mono.py`), the `aruco` clearance source (`clearance_sources/aruco.py`), the Pi 4 setup
(`pi/setup_pi.sh`: `ov9281,arducam` overlay, Pi 4 UARTs) and the service (`pi/pushpak.service`). Where §2 and §6.2
below say "needs changing" or "to write", that was the state when this was written. The hardware steps of §6.1 and
§7 are still open.

---

## 0. Update: no optical flow, only a TF-Luna

**Still feasible, but the camera now has to do two jobs: clearance *and* horizontal position.**

**Why:** indoors there is no GPS, and ArduPilot's GUIDED mode refuses to fly without a horizontal position or
velocity estimate ("Need Position Estimate"). The MTF-01's optical flow was going to provide that. The TF-Luna can't:
it measures **one distance straight down**, nothing sideways. GUIDED_NoGPS doesn't help either: it accepts only
attitude targets and can't hold position.

**Fix: the ArUco markers also give the position.** Every marker has a unique ID. Measure each marker's **X, Y**
position on the course with a tape measure. The pose of each visible marker then tells the Pi where the camera
is in X and Y. The Pi sends that to the Pixhawk as `VISION_POSITION_ESTIMATE` ("external navigation").
This is the documented ArduPilot method: [Non-GPS Position Estimation](https://ardupilot.org/dev/docs/mavlink-nongps-position-estimation.html),
and the ArUco example [Indoor autonomous flight with ArUco boards](https://ardupilot.org/dev/docs/ros-aruco-detection.html).
It needs only **X, Y** from the map, not the heights. Each surface's height is still **measured** by the camera, so
the terrain estimation stays honest (§7.2).

| | With MTF-01 (old plan) | With TF-Luna only (now) |
|---|---|---|
| Horizontal position / speed | Optical flow → EKF (`EK3_SRC1_VELXY = 5`) | **ArUco markers → `VISION_POSITION_ESTIMATE` → EKF** (`EK3_SRC1_POSXY = 6`) |
| Clearance | ArUco | ArUco (unchanged) |
| Height in the EKF | Barometer | Barometer (unchanged) |
| Heading | Compass | Compass, or the markers' yaw (`EK3_SRC1_YAW = 6`) if the compass stays bad indoors |
| No marker visible | No clearance, flow still holds position | **No clearance and no position** → EKF failsafe → Land (`FS_EKF_ACTION = 1`, already set). Markers must be in view **all the time**, including on the ground before take-off |
| Extra work | Configure the flow | **Write the marker-position code, time-stamp it, tune `VISO_DELAY_MS`.** This is the hardest new step |

**The 45° portrait mount (§4) becomes more important:** it keeps **7–11 markers** in view, so position never depends
on a single marker. On the ground (camera 12 cm above the floor) it sees about 2 cm to 90 cm ahead, so the first
markers are in view before arming.

**What the TF-Luna can and can't do here:**

| | Verdict | Why |
|---|---|---|
| Clearance control | ❌ **Not allowed** | Brief: a downward ToF/LiDAR may not be the primary terrain-distance measurement |
| Horizontal position | ❌ **Can't** | It measures a single distance, not motion |
| Ground truth at 10 cm clearance | ❌ weak | **Minimum range 0.2 m** and **±6 cm accuracy** (0.2–3 m). Mounted ~10 cm above the skids, it sees ~20 cm at 10 cm clearance: right at its limit. ±6 cm is larger than the 10 cm target |
| Ground truth / logged comparison at 20 cm clearance | ⚠️ rough check only | ~30 cm range is valid, but ±6 cm is coarse. The marker map + side-view video is better ground truth |
| Needed at all? | **No** | Optional: log it in 20 cm mode as a sanity check. If you do: ArduPilot `RNGFND1_TYPE = 27` (serial) or `25` (I2C), [Benewake page](https://ardupilot.org/copter/docs/common-benewake-tf02-lidar.html). Keep it out of the EKF (`EK3_RNG_USE_HGT = -1`) and set `SURFTRAK_MODE = 0`, so it never drives the height |

**Lower-risk alternative:** if the lab can lend you, or you can buy within a day, **any ArduPilot-supported optical-flow
sensor** (MTF-01, Matek 3901-L0X, etc.), go back to the flow plan. Flow is a configuration job; marker-based position
is a programming job. Ask the lab first (Q11 in §8).

Everything under [aruco/](aruco/) was generated and checked by the scripts in that folder. Run them from the repo
root with `.venv/bin/python`:

- `make_markers.py`: print sheets and figures
- `check_detection.py --tilt 45 --portrait`: simulated detection accuracy
- `compare_mounts.py`: mount comparison

---

## 1. Short answer

**Yes, it is feasible**, under the conditions in §1.2.

| Question | Answer | How it was checked |
|---|---|---|
| Can one OV9281 see and read the markers at 10 cm and 20 cm clearance? | **Yes.** 80 mm markers every 10 cm: **2–11 markers fully in view** depending on the mount, even with 10 cm sideways drift. | Geometry of your real camera (HFOV 75°, 12 cm above the skids, 10 cm ahead of centre), §3–§4 |
| Is the measured clearance accurate enough? | **Yes, in simulation:** per-frame error (median of the visible markers) **1–3 mm RMS**, worst **3–11 mm**, for every mount tested. Real lens, focus and calibration errors come on top: a 2 % calibration error alone adds ~4–6 mm. | Rendered camera images + OpenCV `ArucoDetector` + `solvePnP` ([aruco/check_detection.py](aruco/check_detection.py)) |
| Can it see a box **before** it gets there? | **Depends on the mount angle.** The current 60° mount reads a box-top marker only **5 cm** before reaching a 10 cm box in 10 cm mode, and too late for a 15 cm box. **45° down, portrait gives ≥ 37 cm.** | §4, [aruco/compare_mounts.py](aruco/compare_mounts.py) |
| Is it allowed? | **Yes.** The team confirmed markers on the terrain are allowed. Markers read by a camera are vision, which the brief requires ("Vision must be the primary method…"). | [problem-statement/course_project_problems_description.pdf](../problem-statement/course_project_problems_description.pdf), page 7 |
| Can ArduPilot fly autonomously indoors without GPS? | **Yes**, if something gives it a horizontal position. With **no optical flow**, that has to be the **ArUco markers** (`VISION_POSITION_ESTIMATE`, §0), with the Pi commanding **GUIDED** mode. Both are documented ArduPilot setups. | [ArduPilot docs, §9](#9-references-check-these-yourself) |
| Is a Pi 4 fast enough? | **Very likely**, but measure it. ArUco detection on a 640 × 400 grey image is much lighter than the stereo matching the project planned before. Target ≥ 15 Hz. | Measure on the Pi (step 3 in §7) |

What the simulated camera sees at 10 cm clearance with the recommended mount (green = detected marker):

![simulated camera view, 45° portrait, 10 cm](aruco/sim_camera_view_10cm_45deg_portrait.png)

### 1.1 ArUco does *one* job, not all of them

Flying autonomously needs **four** things. ArUco solves the project-specific one:

| What the autopilot needs | Indoors, from what | Status |
|---|---|---|
| Attitude (roll, pitch, yaw rate) | Pixhawk IMU | ✅ works (it flies in AltHold) |
| **Height above the terrain (clearance)** | **Camera + ArUco markers** → Pi 4 → `DISTANCE_SENSOR` to the Pixhawk | 🆕 this document |
| Horizontal speed / position (no GPS indoors) | ~~MTF-01 optical flow~~ **(no MTF-01)** → **ArUco marker positions → `VISION_POSITION_ESTIMATE` → EKF** (`EK3_SRC1_POSXY = 6`), §0 | ❌ to write; EKF still on GPS |
| Something that decides where to go | Pi script in **GUIDED** mode: take off → fly forward slowly → land | ✅ code exists ([flight/](../flight/), [try/](../try/)) |

Without a position source, the drone can't hold its position or fly a straight line indoors, even if the clearance
works perfectly. With no optical flow, **§7.1 (markers also give position) is now required, not optional.**

### 1.2 Conditions for "feasible"

1. **The drone hovers steadily first.** The 2026-12-01 session report found a **left roll on lift-off**, a **constant yaw
   imbalance** and an **uncalibrated compass** ([Session_Report_2026-12-01.md](Session_Report_2026-12-01.md)).
   Autonomy amplifies these. Fix them, and get a 30 s steady AltHold hover, before anything else.
2. **Markers everywhere the camera looks**: on every box top, on the ramps **and on the floor between boxes**.
   With a single camera, **the markers are the only clearance measurement**: no marker means no clearance **and no position**
   (there is no optical flow). The drone must then stop and hover, then land.
3. **Markers stay flat.** Prop wash will lift paper. Glue the whole back, not just the corners.
4. **A good camera calibration** (ChArUco board, §5.2). The distance error is proportional to the calibration error.
5. **The kit's OV9281 board works on its own on the Pi 4** (§6.1). This is the first hardware check.
6. **Time.** The brief says projects are evaluated in the **first week of December**, which is this week.
   §7 lists the shortest test sequence.

---

## 2. What I read in the repo (current state)

| Item | Value now | Source |
|---|---|---|
| Flight controller | Radiolink Pixhawk V3.0 (fmuv3), **ArduCopter 4.7.3**, QUAD/X | [information.md](information.md), [board_dump_2026-12-01/fc_info.json](board_dump_2026-12-01/fc_info.json) |
| Ground station | QGroundControl | [information.md](information.md) |
| Flight modes | `FLTMODE1–3` = Stabilize, `FLTMODE4–6` = AltHold | `fc_params.parm` |
| EKF sources | `EK3_SRC1_POSXY = 3`, `VELXY = 3` (**GPS**), `POSZ = 1` (baro), `YAW = 1` (compass) | `fc_params.parm` |
| Flow / rangefinder | `FLOW_TYPE = 0`, `RNGFND1_TYPE = 0` (**both off**) | `fc_params.parm` |
| GPS | `GPS1_TYPE = 1` (on; turn off indoors) | `fc_params.parm` |
| Camera | **One OV9281** (1 MP, **global shutter**, monochrome, no IR-cut, M12 lens, 75° HFOV) from the B0266 kit | [CHAT_SUMMARY.md](../CHAT_SUMMARY.md), team decision |
| Companion | **Raspberry Pi 4 Model B** | team decision, [try/README.md](../try/README.md) |
| Optical flow | **None.** The MTF-01 from the component list isn't available | team, 2026-12-01 |
| Distance sensor | **Benewake TF-Luna** (0.2–8 m, ±6 cm, 2° beam). Not allowed for clearance control; optional log only (§0) | team, 2026-12-01 |
| Flow-based setup in the repo | [ardupilot/params_pushpak.parm](../ardupilot/params_pushpak.parm) and [try/README.md](../try/README.md) use `EK3_SRC1_VELXY = 5` (flow) and forward the MTF-01: **must change to ExtNav** (§6.2) | |
| Companion software | Already sends `DISTANCE_SENSOR`, GUIDED velocity setpoints, the indoor EKF origin, and forwards the MTF-01 flow | [flight/bridge.py](../flight/bridge.py), [flight/mtf01.py](../flight/mtf01.py) |
| Camera capture code | Written for the **stereo HAT on a Pi 5** | [camera/arducam.py](../camera/arducam.py), [pi/setup_pi.sh](../pi/setup_pi.sh): **needs changing** (§6.2) |

So most of the flight plumbing exists. **ArUco replaces the stereo depth step** (SGBM → RANSAC) as the clearance
source. The bridge, controller, mission and failsafes stay the same.

---

## 3. Feasibility numbers on flat floor

One OV9281 at 640 × 400 px (the 75° side is the long side). Camera 12 cm above the skid bottom, 10 cm ahead of centre.

| | 10 cm clearance | 20 cm clearance |
|---|---|---|
| Camera height above the surface | 22 cm | 32 cm |
| Distance to the image centre at 45° / 60° | 31 / 25 cm (inside the 18–84 cm focus range) | 45 / 37 cm |

Marker size and spacing compared, current 60° landscape mount (minimum number of markers fully in view while the drone moves):

| Marker / spacing | 10 cm mode | 20 cm mode | Comment |
|---|---|---|---|
| 50 mm / 10 cm | 2 | 3 | only 28 px at 20 cm: marginal |
| **80 mm / 10 cm** | **2** | **3** | **chosen**, 46–70 px minimum |
| 80 mm / 15 cm | 1 | 2 | fewer markers to print, but no spare at 10 cm |
| 100 mm / 10 cm | 1 | 3 | too big to fit whole in view at 10 cm |

At 45° portrait the same 80 mm / 10 cm markers give 7–11 in view, so 80 mm / 10 cm works for every mount.

---

## 4. Camera mount: 45° down, turned 90°, is recommended

The angle decides **how early the drone sees a box**. A marker on a box top is only a few cm below the camera, and a
steep camera sees only a short stretch of a surface that close. The drone must see the step, stop and climb
**before** its front reaches the box. With a slow approach (≤ 0.1 m/s), detection latency and braking need roughly
**≥ 10 cm** of warning.

"Portrait" means the camera board is **turned 90°**, so its wide 75° side looks along the course instead of across it.

| Mount | Markers in view, drift 0/10/15 cm: 10 cm mode | Same: 20 cm mode | Warning before a 5/10/15 cm box: 10 cm mode | Same: 20 cm mode | Clearance error per frame, RMS / worst (10 cm, 20 cm mode) |
|---|---|---|---|---|---|
| 60° landscape (current) | 2 / 2 / 1 | 3 / 3 / 3 | +13 / **+5** / **−2** ❌ | +27 / +20 / +13 | 1.3/2.7, 3.8/6.1 mm |
| 60° portrait | 4 / 2 / 0 | 7 / 6 / 3 | +28 / +17 / **+5** | +52 / +40 / +28 | 1.6/3.4, 3.3/7.0 mm |
| 45° landscape | 4 / 4 / 3 | 6 / 6 / 6 | +35 / +21 / **+7** | +62 / +48 / +35 | 1.1/2.5, 3.0/10.7 mm |
| **45° portrait** ✅ | **11 / 9 / 7** | **11 / 10 / 8** | **≥ +68 / ≥ +68 / +37** | **≥ +68 (all)** | 3.0/9.1, 2.8/8.1 mm |
| 75° landscape | 1 / 1 / 0 | 2 / 2 / 2 | +3 / −2 / never | +11 / +7 / +3 | — |
| 90° (straight down) | 1 / 1 / 0 | 2 / 2 / 2 | −4 / −6 / never | +1 / −1 / −4 | — |

(+ = seen that far before the drone's front reaches the box; − = too late. "≥ +68" is the edge of the search range.)

![mount comparison](aruco/mount_comparison.png)

**Why 45° portrait:**
- It's the only mount that sees a **15 cm box in 10 cm mode** in time (+37 cm).
- It tolerates the most sideways drift (7+ markers in view at 15 cm drift).
- Accuracy is a bit lower than at 60° (distant markers are small), but still **≤ ~1 cm worst case**.
  Use the **nearest, largest markers** for the clearance under the drone, and the far ones only to see steps coming.

**Straight down is the worst choice** for this course: it reads the box only after the drone is over it.

**What changes physically:** the existing 3D-printed wedge is 60°. Print a **45° wedge** with the board pocket turned
90°, and keep the camera 10 cm ahead of centre. Check in the first image that no landing-gear leg or prop guard is in
view (a 45° portrait view also looks ~7° behind straight down).

If your boxes are never taller than ~5 cm in 10 cm mode, the current 60° mount is enough. See Q2 in §8.

---

## 5. The ArUco markers

### 5.1 Which marker

- **Dictionary `DICT_4X4_50`**: 4 × 4 data bits give the largest cells for a given size, so it's the easiest to read
  up close and at low resolution. 50 IDs is enough for a 3 m course.
- **Black square 80 mm** (6 cells of 13.3 mm: a 1-cell black border + 4 × 4 data). **White border ≥ 9 mm** around it.
- **IDs 0–39**: 30 for a 3 m course at a 10 cm pitch, plus 10 spares.
- The calibration board uses a **different dictionary (`DICT_5X5_100`)**, so it can never be mistaken for a terrain marker.

![ArUco examples](aruco/aruco_marker_examples.png)

### 5.2 Files to print

| File | What |
|---|---|
| [aruco/aruco_4x4_50_80mm_ids00-39_A4.pdf](aruco/aruco_4x4_50_80mm_ids00-39_A4.pdf) | 10 A4 pages, 4 markers each, with cut lines, ID labels and a 50 mm check bar. Vector, exact size. Checked: all 40 IDs decode correctly and measure 80.0 mm. |
| [aruco/charuco_calibration_7x10_25mm_A4.pdf](aruco/charuco_calibration_7x10_25mm_A4.pdf) | Camera calibration board, 7 × 10 squares of 25 mm. Checked: all 54 corners detected. |
| [aruco/print_sheet_page1_preview.png](aruco/print_sheet_page1_preview.png) | Preview of page 1 |

Print rules:
1. Print at **100 % / "Actual size"**, never "Fit to page". A **laser printer** gives the sharpest black. Use **matte** paper.
   Don't laminate: glossy film reflects the lab lights straight into the camera.
2. Measure the **50 mm bar** and one **80 mm black square** with a steel ruler. If the square is off, use the
   measured size in the code, or the clearance is off by the same percentage.
3. Write the ID on the back before cutting, and cut on the dashed line so the white border stays.
4. Glue the **whole back** (glue stick or spray adhesive), or tape all four edges. Prop wash at 10 cm will lift a loose corner.

### 5.3 How to place them on the cardboard terrain

![terrain layout example](aruco/terrain_layout_example.png)

(The camera rays in this figure show the 60° mount. With 45° portrait the camera sees much further ahead, §4.)

- **One row along the centre line**, **one marker every 10 cm**, numbered in flight order (ID 0 at the start).
- **On every surface the drone flies over**: floor sections, box tops and ramps. On a ramp the marker lies flat on
  the slope; its pose then gives the slope angle directly (brief item 7, "sloped or differently oriented sections").
- On **every surface** (each box top, each ramp, each stretch of floor), put the **first and last tile flush with its two edges** (paper edge on the cardboard edge), then the others evenly between, **at most 10 cm apart**. The camera only measures where there is a tile: an uncovered strip at the end of a box top is invisible, and in the simulation that made the drone think it had already left the box (fixed by this rule, `sim/marker_camera.py`).
- Keep each marker **flat and whole on one face**. Don't bend one over a box edge; leave a gap instead.
- Same rotation for every marker (the printed arrow pointing in the flight direction). Clearance doesn't need this,
  but it makes the yaw from the markers consistent if you use it later.
- **Write down each marker's position and height** (tape measure). This is your **ground truth**: it gives the
  "measured clearance-tracking error" deliverable without any extra sensor. Don't feed it to the controller (§7.2).
- Box tops narrower than ~10 cm hold no full marker. Make the narrowest box ≥ 12 cm wide, or accept a gap there.

### 5.4 How clearance comes out of a marker (the idea)

1. `ArucoDetector.detectMarkers()` finds the 4 corners and the ID of each marker.
2. `solvePnP(..., SOLVEPNP_IPPE_SQUARE)` with the calibrated camera matrix and the 80 mm size gives the marker's
   pose in the camera frame (rotation + translation, in metres). One camera is enough because the marker size is known.
3. The distance from the camera to the **marker's plane** = |marker normal · translation|.
   The height of that surface below the skids = that distance − 12 cm (camera above skids), corrected for the
   drone's tilt and the camera's 10 cm forward offset.
4. Group markers by surface. Take the **median** of the nearest ones for the surface the drone is over, and treat a
   surface ahead that is higher as a **step** (stop → climb → go). Store each surface's height by its along-track
   position, so the controller knows what is **under** the drone after it has passed the camera's view.
   The existing look-ahead/step logic in [flight/controller.py](../flight/controller.py) already works this way.
5. Send the result to the Pixhawk as `DISTANCE_SENSOR` (already done by [flight/bridge.py](../flight/bridge.py)).

---

## 6. What is needed: physical and software, separately

### 6.1 Physical (hardware, course, safety)

| # | Item | Have? | Notes |
|---|---|---|---|
| 1 | 450 frame, 4 × 2212 1000KV, 4 × 30 A ESC, 10 × 4.5 props, Radiolink Pixhawk V3.0, FS-i6X | ✅ | Fix the left roll / yaw imbalance first |
| 2 | **One OV9281 board** from the Arducam B0266 kit + the kit's **15-pin ↔ 22-pin cable** (300 mm, for a Pi 4) | ✅ | No CamArray HAT. ⚠️ **Check first that one kit board works alone on the Pi 4**: Arducam's OV9281 page covers the standalone module, not the kit boards, and one forum thread reports trouble doing this. Check that the cable's contacts match both connectors |
| 3 | Raspberry Pi 4 Model B + cooler/fan + microSD + **5 V ≥ 3 A** UBEC | ✅ | Pi 4 wiring (TELEM2 → pins 8/10; the MTF-01 pins are no longer used) is in [try/README.md](../try/README.md) §1 |
| 4 | ~~MicoAir MTF-01 optical flow~~ | ❌ not available | Position now comes from the markers (§0). If the lab can lend any optical-flow sensor, that's the lower-risk path |
| 4b | Benewake TF-Luna | ✅ (optional) | Not for control (brief). Log only, in 20 cm mode. Leaving it off the drone is fine |
| 5 | **45° camera wedge, board turned 90°** (3D print) | ❌ | §4. Rigid: vibration blurs and shifts the image |
| 6 | **Printed ArUco markers** (40 × 80 mm, 10 A4 pages) | ❌ print | §5.2 |
| 7 | **ChArUco calibration board** on a stiff, flat board (foam board / acrylic) | ❌ print | §5.2 |
| 8 | Cardboard boxes, ramps (slopes), course ≤ 3 m long, ≥ 40–50 cm wide | in progress | Narrowest box top ≥ 12 cm |
| 9 | Glue stick / spray adhesive, double-sided tape | ❌ | Markers must not lift in prop wash |
| 10 | **Marker X/Y positions measured to ±5 mm** (tape measure, a straight reference line along the course) | ❌ | The position estimate is only as good as this map. Start the drone with the first markers in view |
| 11 | Even, bright lighting (no direct spotlights on the markers) | ? | Global shutter + short exposure = sharp images, but it needs light |
| 12 | **Safety net or tether**, clear area ≥ 2 m around, kill switch on the RC | ? | The RC pilot can always switch to AltHold/Stabilize |
| 13 | Tape measure + phone on a tripod (side view) | ✅ | Ground truth and demo video |
| 14 | Fully charged LiPos (12.4–12.6 V) + spare props | ✅ | The last flight was on a 40 % battery |

The IR dot projector isn't needed for ArUco. Leave it off: its dots on the markers only add noise.

### 6.2 Software

| # | Item | Status | Notes |
|---|---|---|---|
| 1 | **ArduCopter parameters for indoor, no-GPS flight with external navigation** | ❌ not loaded | `GPS1_TYPE = 0`, **`VISO_TYPE = 1`** (MAVLink), **`EK3_SRC1_POSXY = 6`** (ExternalNav), **`EK3_SRC1_VELXY = 0`** (or 6 if you also send velocity), `EK3_SRC1_POSZ = 1` (baro), `EK3_SRC1_VELZ = 0`, `EK3_SRC1_YAW = 1` (compass) or 6 (markers), `VISO_POS_X/Y/Z` = camera offset from the centre (0.10 / 0 / ≈ 0.05 m, measure), `VISO_DELAY_MS` = measured camera-to-message latency (start ~80), `FLOW_TYPE = 0`, `RNGFND1_TYPE = 0` (or the TF-Luna for logging only, with `EK3_RNG_USE_HGT = -1`, `SURFTRAK_MODE = 0`), `FS_THR_ENABLE = 3` (radio lost → Land), `FS_EKF_ACTION = 1` (Land). The rest of the [try/README.md](../try/README.md) §2 table (speeds, battery failsafe) still applies. Verify every value against the official pages in §9 for 4.7 |
| 2 | Compass calibration + Level Horizon in QGC | ❌ | Heading for GUIDED comes from the compass unless you switch to marker yaw |
| 3 | **Marker-position check:** carry the drone by hand along the course (battery unplugged), watch the local position in QGC's MAVLink Inspector | ❌ | Position should track the tape measure within ~2 cm and never jump when markers change |
| 3b | **Marker-position code** on the Pi: per-marker pose → camera X, Y (and yaw) using the X/Y map → median over visible markers → `VISION_POSITION_ESTIMATE` at 15–30 Hz with the capture timestamp | ❌ to write | Replaces [flight/mtf01.py](../flight/mtf01.py) in [flight/main.py](../flight/main.py). The EKF origin is already set by [flight/bridge.py](../flight/bridge.py) |
| 4 | **Pi 4 camera setup for one OV9281** | ❌ | In `/boot/firmware/config.txt`: `camera_auto_detect=0` and `dtoverlay=ov9281,arducam` (Arducam's OV9281 page), reboot, test with `rpicam-still --list-cameras`. [pi/setup_pi.sh](../pi/setup_pi.sh) is written for a Pi 5 + stereo HAT (`arducam-pivariety`, `uart2-pi5`): change the camera overlay and use the Pi 4 UART overlays from [try/README.md](../try/README.md) |
| 5 | **Single-camera capture** | ❌ | [camera/arducam.py](../camera/arducam.py) expects a side-by-side stereo frame. Add a mono class: picamera2, 1280 × 800 → 640 × 400 grey, fixed short exposure (~2–4 ms) |
| 6 | OpenCV ≥ 4.7 (the `ArucoDetector` class) + pymavlink on the Pi | partly | Check `python3 -c "import cv2; print(cv2.__version__)"` on the Pi. The laptop venv has 5.0 |
| 7 | **Camera calibration with the ChArUco board** (at the resolution you fly at) | ❌ | OpenCV "Calibration with ArUco and ChArUco" |
| 8 | **New clearance source: `aruco`** next to `vision` in [clearance_sources/](../clearance_sources/) | ❌ to write | detect → solvePnP → plane distance → tilt correction → nearest-surface median + step flag → `ClearanceEstimate`. Same interface, so the bridge/controller don't change. Update `config/drone.yaml` (tilt 45°, portrait, monocular) |
| 9 | Bridge, controller, mission, failsafes (GUIDED take-off, velocity setpoints, `DISTANCE_SENSOR`, EKF origin, land) | ✅ exists | [flight/](../flight/). Add: **no marker for > 0.5 s → stop and hover; > 2 s → Land** |
| 10 | Logging: frames + detections + clearance + Pixhawk `.bin` logs | partly | Needed for the report and the error numbers |
| 11 | Ground-truth comparison (marker map vs. logged clearance) | ❌ | [tools/analyze_logs.py](../tools/analyze_logs.py) can be extended |

---

## 7. Plan, step by step (each step has a pass test)

> Bench steps are done with the **battery unplugged** (Pi on a USB-C supply or power bank). Props stay mounted, so
> never plug the flight battery in during bench work.

| Step | Do | Pass when |
|---|---|---|
| 0 | Fix the left roll and yaw imbalance, calibrate the compass, charge the batteries ([Session_Report_2026-12-01.md](Session_Report_2026-12-01.md)) | 30 s steady AltHold hover, no heading drift |
| 1 | **One kit OV9281 on the Pi 4** (§6.2 item 4) | `rpicam-still --list-cameras` lists the ov9281; a sharp image at 30 cm (lock the M12 focus at ~30 cm) |
| 2 | Print the markers and the board (§5.2), measure the 50 mm bar and the 80 mm squares | both exact to ±0.5 mm |
| 3 | Calibrate (ChArUco, 20–30 views at 20–80 cm, different angles). Time ArUco detection on the Pi 4 | reprojection error < 0.5 px; **≥ 15 Hz** at 640 × 400 |
| 4 | Print and fit the 45° portrait wedge. Bench test: hold the drone above a marker at 22 / 27 / 32 cm (tape measure) | printed distance within ±5 mm |
| 5 | Hand-carry test: battery unplugged, carry the drone over the real course at ~10 and ~20 cm, log everything | clearance always valid, steps seen in time, matches the marker map |
| 6 | Load the ExtNav parameters (§6.2 item 1). Hand-carry with the marker-position code running (§6.2 item 3) | EKF reports a good horizontal position; it tracks the tape within ~2 cm |
| 7 | **Loiter** hover over the markers (RC in hand, AltHold on the switch) | holds position within ~10–20 cm for 30 s, no toilet-bowling |
| 8 | **GUIDED from the Pi**: take off → hover → land ([try/takeoff_right_land.py](../try/takeoff_right_land.py)), flat floor, markers | lands near where it took off |
| 9 | GUIDED forward over flat floor with markers, clearance 20 cm, slow (≤ 0.1–0.2 m/s) | clearance error < 3 cm, no lost-marker stops |
| 10 | Over the boxes and ramp: 20 cm → 15 cm → 10 cm | steps handled (stop → climb → go), lands at the end |
| 11 | Full course runs, logs, video, error numbers for the report | repeatable over 3+ runs |

### 7.1 The markers also give position (now REQUIRED: there is no optical flow)

Because every marker has a known ID and a measured X, Y position, the camera pose relative to the visible markers
gives the drone's **position on the course**, not just its height. Sent as `VISION_POSITION_ESTIMATE`, this is the
EKF's only horizontal source. ArduPilot has an official guide for this (downward camera + ArUco board). Watch for:
- **Time stamps:** use the image capture time, not the send time, and set `VISO_DELAY_MS` to the real delay.
  Forum users report the EKF ignoring vision messages when the timing is wrong.
- **Rate:** at least 4 Hz (ArduPilot's minimum), aim for 15–30 Hz.
- **No jumps:** the median over all visible markers keeps the position smooth when one marker leaves the view. An
  error in the tape-measured map shows up as a jump, so measure carefully.
- **Frames:** the marker-map X axis = the course direction. Arm with the drone facing along +X, so the EKF's
  local frame and the map agree (or rotate by the compass heading).

### 7.2 Keep it honest with the brief

- Use the markers' **known size** and **IDs**, but let the drone **measure** each surface's height with the camera.
  Use the hand-measured marker map **only as ground truth** for the error analysis. A pre-loaded height map would
  turn "vision-based terrain estimation" into a lookup table.
- Keep the TF-Luna out of the clearance control (log it only). It's fine as a logged comparison in 20 cm mode.

---

## 8. Open questions

Answered: ~~Pi 4 or 5~~ → **Pi 4 Model B**. ~~Which camera~~ → **one OV9281 from the kit**. ~~Markers allowed~~ → **yes**.

1. **Box heights:** what is the **tallest box** and the **steepest slope**? If nothing is taller than ~5 cm in 10 cm
   mode, the current 60° mount is enough; otherwise use 45° portrait (§4).
2. **Mount:** OK to print a new 45° wedge with the board turned 90°?
3. **Evaluation date** and test conditions (the brief says first week of December).
4. **Clearance targets:** still 20 cm, then 10 cm?
5. **Course details:** width, narrowest box top, any gaps between boxes?
6. ~~MTF-01 wiring~~ → **no MTF-01, only a TF-Luna** (§0).
7. **Lab:** floor type (texture for the flow?), lighting, safety net available, ceiling height?
8. **Printer:** laser or inkjet, matte paper available?
9. Is the **left roll / yaw imbalance / compass** problem from 2026-12-01 fixed yet?
10. Must the drone **take off from and land on the floor**, or may it start on the course?
11. **Can the lab lend an optical-flow sensor** (MTF-01, Matek 3901-L0X or similar)? If yes, the flow plan is lower risk than marker-based position.

---

## 8b. Simulation results: no mocap vs mocap (2026-12-01)

Both methods were coded and flown in **ArduCopter 4.7.3 SITL** with GPS and optical flow off, the same ArUco clearance
pipeline (one OV9281, 45° portrait, 50 ms camera delay, pixel noise, 2 % missed detections), the same 12 flights
(2 courses × 20/15/10 cm × 2 seeds) plus 4 stress scenarios. Only the drone's position source differs.
Full report: [reports/method_comparison.md](../reports/method_comparison.md). Code: branch `ardupilot-migration`
(no mocap, `flight/marker_position.py`) and branch `mocap_exp` (mocap, `flight/mocap.py`, lab guide `Debug/Mocap_Setup.md`).

| | No mocap (markers give position) | Mocap |
|---|---|---|
| Flights finished and landed | 12/12 | 12/12 |
| Below the failsafe floor | 0 | 0 |
| Clearance RMSE vs setpoint (mean) | 6.0 cm | 6.0 cm |
| Lowest true clearance, 10 cm mode | 7.1 cm | 7.9 cm |
| Horizontal position error RMS / worst | 8.4 / 20.5 mm | 5.1 / 10.9 mm |
| Harsh camera (1 px noise, 20 % misses, 100 ms) | 2/2, position worst 21 mm | 2/2, worst 8 mm |
| 30 cm of course without readable markers (2 places) | 4/4, no hover | 4/4, no hover |
| **1 m without readable markers** | hovers, lands blind: **9.6 cm drift, estimate 32 cm wrong** | hovers, lands: **3.4 cm drift, estimate 7 mm** |

![comparison](../reports/method_comparison.png)

**What it means**
- **Terrain clearance (the graded part) is the same with both methods.** The clearance comes from the markers in both
  cases; the 6 cm RMSE is the controller's deliberate early climbs before steps, not the estimate (median clearance
  error is mm-level).
- **Mocap gives a better and more robust drone position**, and it keeps working when the markers can't be read. The
  no-mocap position is good (≈ 1 cm) **as long as markers are in view**; without them it drifts.
- In SITL the compass is perfect. On the real drone the compass is a known problem (§1.2), which favours mocap
  (heading from the mocap, compass off).
- Not simulated: real lens/focus/lighting, the mocap's infrared strobes on the OV9281 (no IR-cut filter), Wi-Fi delay,
  the Pi 4's frame rate. Check those on the hardware (§7, `Debug/Mocap_Setup.md` §5).

## 9. References (check these yourself)

**ArduPilot (official docs)**
- Indoor Flying Guidelines: https://ardupilot.org/copter/docs/indoor-flying.html
- Optical Flow Sensor Testing and Setup (EKF source values, flow-vs-attitude check): https://ardupilot.org/copter/docs/common-optical-flow-sensor-setup.html
- MicoAir MTF-01 (protocol `mav-apm`, `mav_id` ≠ 1 for 4.5+, orientation): https://ardupilot.org/copter/docs/common-mtf-01.html
- EKF Source Selection and Switching: https://ardupilot.org/copter/docs/common-ekf-sources.html
- Rangefinders (incl. MAVLink type 10): https://ardupilot.org/copter/docs/common-rangefinder-landingpage.html
- Surface Tracking (why not to set `EK3_SRC1_POSZ` to rangefinder): https://ardupilot.org/copter/docs/terrain-following-manual-modes.html
- Understanding Altitude: https://ardupilot.org/copter/docs/common-understanding-altitude.html
- Copter Commands in Guided Mode (`SET_POSITION_TARGET_LOCAL_NED`, velocity mask, resend ≥ 1 Hz): https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html
- Non-GPS Position Estimation (option B): https://ardupilot.org/dev/docs/mavlink-nongps-position-estimation.html
- Indoor autonomous flight with ArduCopter, ROS and ArUco boards (option B example): https://ardupilot.org/dev/docs/ros-aruco-detection.html
- Complete parameter list (check names/units for 4.7): https://ardupilot.org/copter/docs/parameters.html
- Guided mode / Guided_NoGPS (NoGPS accepts attitude targets only, can't hold position): https://ardupilot.org/copter/docs/ac2_guidedmode.html
- Benewake TF02-Pro / TF03 / TF-Luna rangefinders (`RNGFND1_TYPE = 27` serial, `25` I2C): https://ardupilot.org/copter/docs/common-benewake-tf02-lidar.html
- Example ExtNav parameter set (`VISO_TYPE`, `VISO_DELAY_MS`, `EK3_SRC1_* = 6`), Luxonis OAK-D page: https://ardupilot.org/plane/docs/common-vio-oak-d.html

**TF-Luna**
- Benewake TF-Luna datasheet (A05: 0.2–8 m, ±6 cm at 0.2–3 m, 1–250 Hz): https://files.waveshare.com/upload/c/c3/SJ-GU-TF-Luna_A05_Datasheet.pdf

**Camera (Arducam / Raspberry Pi)**
- Arducam 1MP OV9281 on Raspberry Pi (config.txt overlay, test commands): https://docs.arducam.com/Raspberry-Pi-Camera/Native-camera/Global-Shutter/1MP-OV9281-OV9282/
- Arducam Quick Start (15-pin vs 22-pin cables, contact orientation): https://docs.arducam.com/Raspberry-Pi-Camera/Native-camera/Quick-Start-Guide/
- Raspberry Pi camera software (rpicam-apps, picamera2): https://www.raspberrypi.com/documentation/accessories/camera-software.html
- Forum thread on using a CamArray-kit OV9281 directly on a Pi (I couldn't open it: 403): https://community.robotshop.com/forum/t/issue-using-the-ov9281-that-came-with-the-arducam-camarray-hat-as-a-direct-to-raspberry-pi-camera/105144

**OpenCV (official docs)**
- Detection of ArUco Markers (detect + `solvePnP` pose): https://docs.opencv.org/4.x/d5/dae/tutorial_aruco_detection.html
- Detection of ArUco Boards: https://docs.opencv.org/4.x/db/da9/tutorial_aruco_board_detection.html
- Calibration with ArUco and ChArUco: https://docs.opencv.org/4.13.0/da/d13/tutorial_aruco_calibration.html

**MAVLink**
- `DISTANCE_SENSOR` message: https://mavlink.io/en/messages/common.html#DISTANCE_SENSOR

**Community (useful, not official)**
- Optical flow needs a rangefinder for Loiter-type modes: https://discuss.ardupilot.org/t/navigation-with-optical-flow-only/27999
- "PreArm: Rangefinder1: No Data" with a MAVLink rangefinder (send rate): https://discuss.ardupilot.org/t/prearm-rangefinder1-no-data-when-using-rangefinder-over-mavlink/136664
