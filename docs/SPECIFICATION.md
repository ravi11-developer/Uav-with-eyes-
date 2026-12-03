# Specification: camera + ArUco marker course (no mocap)

Status 2026-12-03, branch `line-demo`. Step-by-step bench/flight sheets: `docs/line_run.md` (tests 1-2),
`docs/test_plan.md` (test 3 and the full hardware test order). To-do list: `docs/next_steps.md`.

## 1. Goal

The drone flies along a straight course of cardboard boxes and keeps a **constant clearance (15 cm) above whatever
surface is under it**: floor or box top. It uses **one camera and printed ArUco markers only**: no GPS, no mocap,
no optical-flow sensor, no TF-Luna / rangefinder in the control.

## 2. How it works

```
markers on the course ──> OV9281 camera (45° down, portrait) ──> Raspberry Pi 4 ──> Pixhawk (ArduCopter, GUIDED)
                          sees the markers                     position, height,    holds / moves the drone
                                                               heading, clearance
```

**The markers are passive paper signposts. The camera is the only sensor that measures where the drone is.**
From each marker it sees, the Pi works out:

| From the image | Gives |
|---|---|
| **Which** marker (its id) + its tape-measured spot on the map | **x**: how far along the course |
| **Where** it is in the image (left / right) | **y**: offset from the centre line |
| **How big** it looks (its real size is known: 76 mm) | **distance** camera → surface, so the **clearance** |
| **How the square is turned / skewed** | **heading** and tilt |

Method: OpenCV ArUco detection + `solvePnP` with a calibrated camera and markers of known size
(*marker-based monocular pose estimation*). One camera is enough because the marker size is known.

**Depth / terrain estimation:** there is no stereo depth map and no neural depth. The **height of every surface
(floor, each box top) is measured by the camera from the markers on it** (`clearance_sources/aruco.py`), never typed
in. The hand-measured heights are only **ground truth** for the report. A pre-loaded height map would turn
"vision-based terrain estimation" into a lookup table.

**Limit:** the drone only "sees" surfaces that carry markers. A surface or obstacle without markers is invisible.

**Without the camera** the Pixhawk has only its IMU and barometer: it drifts sideways and cannot hold 15 cm
(the barometer is off by tens of cm indoors).

## 3. Hardware

| Item | Value |
|---|---|
| Camera | Arducam OV9281 (1 MP, global shutter, mono), 110° lens, on the Pi's CSI port |
| Mount (planned; **measure and confirm**) | 45° below horizontal, **portrait** (long image side looking along the course), lens 12 cm above the landing-gear bottom, 10 cm ahead of the drone's centre |
| Computer | Raspberry Pi 4, USB to the Pixhawk |
| Autopilot | Pixhawk, ArduCopter 4.7.3, GUIDED mode |
| RC | FlySky FS-i6X: **SwA = motor stop**, **SwC** up = Stabilize / middle = Loiter / down = Guided |

## 4. Markers

| Property | Value |
|---|---|
| Dictionary | **DICT_4X4_50** |
| Ids | **0 – 39**, used in order from the start |
| Black square (what the code uses) | **76 mm** (measured; printed at 95 %. A full-size print is 80 mm) |
| Tile incl. white border | **93 mm** (white border ~8.5 mm on every side) |
| Config | `config/drone.yaml` → `aruco.marker_size_m: 0.076`, `tile_size_m: 0.093` |
| File | `markers/aruco_4x4_50_80mm_ids00-39_A4.pdf` |

- Print on **matte** paper. Next time print at **100 % / Actual size** (80 mm), then set `marker_size_m: 0.080`.
  Any size works as long as the config holds the **measured** value: a wrong value makes every height wrong by the same %.
- Measure 3-4 markers from different sheets: they must all be the same size.
- Cut each tile **with its full white border**. No cardboard may touch the black square.
- **Calibration board** (`markers/charuco_calibration_7x10_25mm_A4.pdf`, a different dictionary, so it is never
  confused with the course markers): if printed on the same printer, its squares are ~23.75 mm instead of 25 mm.
  **Measure one square** and give that value to the calibration (`--square 0.02375`). Glue it flat on cardboard.

## 5. The course

![course views](../line/course_views.png)

*(Drawn by `line/draw_course.py`: the flat part of the course with the planned 76 mm markers. The drone is drawn
as a schematic.)*

### 5.1 Layout

```
 start mark      flat floor (tests 1, 2)             boxes (test 3)
     +  ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ┌──■ ■ ■──┐┌──■ ■ ■──┐
 ────┴───────────────────────────────────────────┘  5 cm   └┘  10 cm  └─── ...
     |<---------------- ≥ 2 m ----------------->|
```

| Item | Value |
|---|---|
| Strip | Plain cardboard, **12 cm wide**, straight, about **4.2 m** long for 40 markers (from 10 cm behind the start mark to 10 cm past the last marker) |
| Start mark | A cross on the centre line, 10 cm from the back end. The drone's centre sits on it, facing along the course |
| First marker | id 0, centre **10 cm** after the start mark |
| Spacing | **10 cm centre to centre** (gap between tiles ~7 mm) |
| Flat part | At least **2 m** of floor with markers before the first box (tests 1 and 2 stay on this part) |
| Longest flight on the flat part | ends **≥ 50 cm before the last marker** (camera looks ahead) |

### 5.2 Cardboard

- **Colour does not matter** for the markers (each one carries its own white border). Plain brown is fine.
- **Matte**, not glossy or laminated. Use **matte paper tape**, not shiny packing tape, near the markers.
- Turn printed sides (logos, barcodes, big black text) face down or cover them: black squares can look like markers.
- **Flat and not warped.** No folds or creases under a marker.
- Long strip from several pieces: e.g. 115 + 100 + 100 + 105 cm, joins at x = 105 / 205 / 305 cm (in the gaps
  between tiles). Same thickness everywhere. **Tape every edge and every join to the floor**: prop wash lifts cardboard.
- *Later only:* if line steering from the strip's edges is added, the strip must contrast with the floor (e.g. white
  strip on a dark floor). The current code does not use the edges.

### 5.3 Boxes (test 3)

- Each box at least **30 cm long** (≥ 3 markers on top) and at least **12 cm wide**.
- Height change between neighbouring surfaces **≤ 5 cm at first** (staircase: floor → 5 → 10 → 15 → 10 → 5 → floor).
  Bigger steps only after the small ones work.
- Flaps taped shut, top flat, **box weighted or taped to the floor**.
- All boxes on the same straight centre line, no gaps between them.

### 5.4 Placing the markers (all surfaces)

1. **Order:** ids 0, 1, 2 … in flight order, starting at the start mark. No id twice.
2. **Direction:** every printed arrow (top edge of the marker) points **along the course, away from the start**.
3. **Centred** on the centre line.
4. **Spacing:** 10 cm centre to centre, **never more than 10 cm** between neighbours.
5. **Only on flat, upward-facing surfaces** (floor, box tops). **Never on vertical box faces.**
6. **On each box top, the first and last tile sit flush with the box's front and back edges**, the others evenly between.
   An uncovered strip at the end of a box is invisible to the camera.
7. **Each tile whole on one face**: never bent over an edge or across a cardboard join. Leave a gap instead
   (never two missing positions in a row).
8. **Glued flat over its whole back**: no bubbles, wrinkles, lifted corners.
9. **After gluing, measure** each marker centre's **x** along the floor from the start mark (for a marker on a box:
   straight down with a set square), and **y** if it is off-centre, ±5 mm. Put x, y in the marker map (§6).
   Also write down each **box height** (±3 mm): **ground truth for the report only**, not given to the drone.
10. **Light:** bright and even, no shadows across the course, IR projector off.

## 6. Software and marker maps

| Test | Program | Marker map (x, y only) |
|---|---|---|
| 1, 2 | `line/line_nav.py` | `line/markers_line.yaml` (y + to the **left**; ids 0-39 at 10 cm…4.0 m) |
| 3 | `flight/main.py --clearance aruco --camera real --position aruco` | `config/markers_course.yaml` (y + to the **right**; placeholders from 15 cm) |

Both maps must hold the **measured** positions of the real course. Note the different **y sign** and start offset of
the two files: they are aligned at the bench session.

## 7. The three tests (same course)

| # | Test | Where | Program | Ready? |
|---|---|---|---|---|
| 1 | **Hover in place** at 15 cm, 20 s | Flat part | `python3 line/line_nav.py --hover 20` | Code ready; SITL: within 0.8 cm mean / 2.2 cm worst |
| 2 | **Straight line, constant height** (15 cm, 5 cm/s) | Flat part only (stop before the first box) | `python3 line/line_nav.py --line 150` | Code ready; SITL 2 m line: 0.7 cm mean / 1.8 cm worst |
| 3 | **Straight line with height changes**: 15 cm above every surface, climbs before each box | Whole course | `flight/main.py` (mode `15cm`: stop, climb, go) | Code ready; SITL box courses: 12/12 flights done, worst true clearance 12.1 cm in 15 cm mode (`reports/nomocap/summary.md`). Not yet set up on the Pi |

- **Always in this order.** Hover proves the drone *knows where it is*; the flat line proves it can *move where it
  should*; the box run adds the *height changes*. Move on only when the current test passes.
- **`line_nav.py` holds 15 cm above the *floor*: never fly it over boxes.**
- Simulator results use an ideal camera: on the real drone expect a few cm of wobble.

## 8. Safety

- **Propellers stay on.** Every bench test is done with the **flight battery unplugged**.
- Pilot always ready: **SwC up = Stabilize** to take over, **SwA = motor stop**.
- Everybody behind the pilot. Start on the start mark, facing along the course.
- The script lands by itself if: no marker for 1.5 s, camera and Pixhawk disagree by 15 cm, 25 cm off the path,
  too high, near the end of the markers, or Ctrl+C. The Pixhawk lands if the Pi stops (2 s), the battery is low,
  or the radio is lost.
- **Before any flight:** fix the left-roll / rear-left motor (M2) imbalance seen in the 2026-12-01 logs
  (`docs/session_report_2026-12-01.md` §5) and check a clean AltHold hover by RC.

## 9. Next steps

1. **Measure** on the drone: camera height, camera ahead, camera tilt (portrait). Marker size: done (76 mm).
2. **Print / prepare:** markers cut with their borders; calibration board glued on cardboard, one square measured.
3. **Build the flat course** (§5.1-5.4) and measure the marker positions.
4. **Bench session** (battery unplugged, ~1-1.5 h): numbers into `config/drone.yaml`, camera set up and focused
   (~30 cm, locked), **camera calibration** (RMS < 0.5 px), Pixhawk parameters backed up and loaded,
   `line_nav.py --check`: z ≈ 0 on the floor, ≈ 15 lifted to 15 cm, y ≈ +5 slid 5 cm left.
5. **Fix the M2 imbalance**, AltHold hover by RC.
6. **Test 1**, then **test 2** on the flat part.
7. **Add the boxes** (§5.3), measure positions and heights, set up `flight/main.py` on the Pi, then **test 3**
   (`docs/test_plan.md` T2 hand-carry over a box first, then flights).
