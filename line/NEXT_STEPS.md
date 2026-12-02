# Line demo: where we are and what's next (2026-12-03)

Goal: the drone hovers over the ArUco markers, then flies straight along the line, using only the camera
(no mocap, no GPS, no optical flow, no TF-Luna). Branch: `line-demo` on GitHub. How to fly: `line/LINE_RUN.md`.

## Done (software)

| What | Where |
|---|---|
| Flight script: `--check` (never arms), `--hover S`, `--line CM`, safety landings | `line/line_nav.py` |
| Drone position / height / heading from the markers | `line/marker_pose.py`, `line/marker_feed.py` |
| Marker map: one marker every 10 cm, ids 0-39, 0.1-4.0 m (correct after gluing) | `line/markers_line.yaml` |
| Pixhawk parameters: the board's verified file, only `VISO_DELAY_MS` and `VISO_POS_M_NSE` changed | `line/params_line.parm` |
| Simulator launcher and run sheet | `line/sim_line.sh`, `line/LINE_RUN.md` |
| Marker detection works with the Pi's older OpenCV | `perception/aruco.py` |

Simulator results (ArduCopter 4.7.3 SITL, the board's parameter file):

| Test | Result |
|---|---|
| Hover 15 s at 15 cm | DONE, 0.8 cm mean / 2.2 cm worst from the setpoint |
| 2 m line at 5 cm/s | DONE, 0.7 cm mean / 1.8 cm worst |
| Markers hidden 1 s mid-line | holds, then finishes the line |
| Markers hidden 3 s | lands and disarms by itself |

The simulated camera is ideal: on the real drone expect a few cm of wobble.

## To do: you, before the bench session

### A. Measure 4 things with a ruler (drone on a flat table, camera mounted)
1. **Camera height:** table to the centre of the camera lens, in cm (planned 12).
2. **Camera ahead:** drone's centre (where the arms meet) forward to the lens, in cm (planned 10).
3. **Camera tilt:** angle of the lens below horizontal (planned 45 deg). Use a protractor or a phone angle/level
   app held against the camera's flat back. The camera must be in **portrait** (long side of the image along
   the line, i.e. pointing forward).
4. **Marker size:** on one printed marker, the **black square only** (not the white border). Should be 8.0 cm.

Write them down like: `height 12, ahead 10, tilt 45, marker 8.0`.

### B. Print
- Markers: `Debug/aruco/aruco_4x4_50_80mm_ids00-39_A4.pdf` at **100 % / actual size**, matte paper.
- Calibration board: `Debug/aruco/charuco_calibration_7x10_25mm_A4.pdf` at **100 %**, glued flat on cardboard.

### C. Course (can be after the bench session, needed before flying)
- White strip **12 cm wide**, straight, about 3-4 m, taped flat on the floor (tape all edges).
- Markers centred on it, **one every 10 cm**, **id 0 at 10 cm** from the start mark, ids in order,
  **all arrows pointing along the line, away from the start**.
- Start mark: a cross on the strip's centre line, 10 cm before marker 0.
- Bright, even light. IR projector off.

### D. Drone ready for the bench session
1. **Flight battery unplugged** (props stay on).
2. Camera ribbon cable in the Pi's camera port.
3. Pixhawk USB cable plugged into the Pi.
4. Pi powered by its own USB-C charger, on the **same Wi-Fi as the laptop**.
5. Calibration board in hand.

Then tell Claude: **"ready"** + the 4 numbers from A.

## Bench session with Claude (~1-1.5 h, battery unplugged)
1. Put the 4 measured numbers into `config/drone.yaml` (`mono_camera`, `aruco.marker_size_m`).
2. Pi: pull `line-demo`, install the camera software (`pi/setup_pi.sh`; if needed, a newer OpenCV in the venv),
   reboot, check the camera image, focus the lens at ~30 cm and lock it.
3. Calibrate the camera: you move the board in front of it for ~5 min
   (`python -m perception.calibration mono-capture` / `mono-calibrate` -> `config/mono_calib.yaml`, RMS < 0.5 px).
4. Back up the Pixhawk's parameters (`vansh/backup_params.py`), then load `line/params_line.parm` (twice, reboot
   between).
5. `python3 line/line_nav.py --check` with the drone on the start mark: must show `OK`, z ~0 on the floor; lift it
   by hand to 15 cm on a tape measure: z ~15; slide 5 cm left: y ~+5.

## First try (~30-45 min, strip laid, battery charged)
1. `python3 line/line_nav.py --check` on the start mark -> `OK`.
2. `python3 line/line_nav.py --hover 20` -> type `go` -> pilot flips SwC to GUIDED.
3. If the hover holds within ~5-10 cm: `python3 line/line_nav.py --line 150`.
4. Pilot always ready: **SwC up = Stabilize** to take over, **SwA = motor stop**.

## Still open / later
- Before any flight: fix the drone's left-roll / rear-left motor (M2) imbalance from the 2026-12-01 logs
  (`Debug/Session_Report_2026-12-01.md` section 5) and check it hovers cleanly in AltHold by RC.
- Tune `VISO_DELAY_MS` to the pose age `line_nav.py` prints in flight.
- Later: obstacles (boxes), curves, line-edge detection, report.
