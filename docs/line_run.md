# Line demo: hover over the markers, then fly straight along the line

No mocap, no GPS, no optical flow, no compass, no TF-Luna. One OV9281 camera on the Pi 4 sees the ArUco markers on
the line; they give the drone's position, height and heading. The Pi sends them to the Pixhawk and flies it.

```
OV9281 (45 deg down, portrait) ──CSI──> Pi 4: line/line_nav.py ──USB──> Pixhawk (ArduCopter 4.7.3, GUIDED)
  markers every 10 cm                       pose -> VISION_POSITION_ESTIMATE, every camera frame
                                            take-off, hover / straight line, land, safety checks
```

**Course frame** (what the script prints): **x** along the line (the printed arrows), **y** to the **left**,
**z** up, cm. 0,0,0 = the start mark on the floor, under the drone's centre. **z = clearance of the landing gear.**

## Files

| File | What |
|---|---|
| `line/line_nav.py` | the flight script: `--check`, `--hover S`, `--line CM` (runs on the Pi; `--sim` on the laptop) |
| `line/marker_pose.py`, `line/marker_feed.py` | markers -> drone pose; camera thread |
| `line/markers_line.yaml` | where each marker is (id, x, y). **Correct it after gluing.** |
| `line/params_line.parm` | Pixhawk parameters (= the board's verified file, 2 vision values changed) |
| `line/sim_line.sh` | the same flights in ArduCopter SITL on the laptop |
| `line/logs/line_<date>.csv` | one log per flight (+ `.events.txt`) |

## Switches (FlySky FS-i6X)

- **SwA (ch5) = motor emergency stop.** Motors stop at once; the drone drops.
- **SwC (ch6):** up = **Stabilize**, middle = **Loiter**, down = **Guided** (the start signal for the script).
- Loiter / Guided work **only while `line_nav.py` runs and markers are in view**. Otherwise only Stabilize flies.

## 1. The course

- White strip **12 cm wide**, straight, glued/taped flat on the floor (all edges taped: prop wash lifts paper).
- Markers (`markers/aruco_4x4_50_80mm_ids00-39_A4.pdf`, printed at **100 %**, black square = **80 mm**: measure
  it) centred on the strip, **one every 10 cm**, **id 0 at 10 cm** from the start mark, ids in order, **all arrows
  pointing along the line, away from the start**. Matte paper, flat, no wrinkles.
- **Start mark**: a cross on the floor, on the strip's centre line, 10 cm before marker 0.
- Measure each marker centre from the start mark (tape along the line, +-5 mm) and correct `line/markers_line.yaml`.
  Delete the lines of markers you did not lay.
- The camera looks ahead: a flight must end at least **50 cm before the last marker** (the script refuses
  otherwise). With markers to 4.0 m: `--line` up to ~340 cm from the start.
- Bright, even light. IR projector off.

## 2. Bench (battery unplugged, props on)

On the Pi (`ssh <pi-user>@raspberrypi.local`, repo in `~/pushpak-vimaan-terrain-clearance`):

```
python3 line/line_nav.py --check
```

Put the drone on the start mark with the **camera** looking along the line. The camera is at the Pixhawk's **tail**
(`mount_yaw_deg: 180` in `config/drone.yaml`), so the Pixhawk's arrow points **back towards the start**, yaw reads
~180, and the drone flies tail-first. Pilot: stand where the drone's nose points away from you, so the sticks are not
reversed. Each line shows camera fps, markers used, the drone's
x / y / z, EKF difference, IMU-vs-camera tilt, and `OK` or `WAIT: <reason>`. Expect:

| Reading | Good |
|---|---|
| camera / pose | >= 12 poses/s |
| markers | >= 2 agree |
| drone on the start mark | x ~0, y ~0, **z ~0** (within 3 cm) |
| EKF off | < 3 cm, yaw < 5 deg |
| IMU-camera tilt | < 4 deg (tilt the drone by hand: both follow) |

Then lift the drone by hand straight up to 15 cm on a tape measure: z must read ~15. Slide it 5 cm left: y ~+5.
If z is wrong on the floor or scales wrong, the camera height/tilt in `config/drone.yaml`, the marker size or the
calibration is off: fix before flying.

## 3. Fly (battery in, everybody behind the pilot)

1. Pilot: transmitter on, **SwA = run**, **SwC = Stabilize**, throttle down. Drone on the start mark.
2. **Hover first:**
   ```
   python3 line/line_nav.py --hover 20
   ```
   Checks pass -> PLAN is printed -> type **go** -> **pilot flips SwC to GUIDED** -> arms, climbs to 15 cm,
   hovers 20 s, lands. Watch the `off setpoint` cm in the status lines.
3. **Then the line** (only if the hover held within ~5-10 cm):
   ```
   python3 line/line_nav.py --line 150            # 1.5 m at 5 cm/s; then --line 250 ...
   ```
   Options: `--height 15` (cm), `--speed 5` (cm/s, max 15), `--hold 3` (s at each end).
4. `RESULT: DONE`. **SwA = stop**, unplug the battery.

## 4. If something goes wrong

| What you see | Who acts |
|---|---|
| Wobbling / drifting but controllable | Pilot: **SwC up = Stabilize**, land with the throttle |
| Heading for something | Pilot: **SwA = motor stop** |
| Markers hidden < 1.5 s | Script: the path pauses, the drone holds |
| No marker 1.5 s, EKF/markers 15 cm apart, 25 cm off setpoint or line, too high, near the end, Ctrl+C | Script lands |
| Pi / script dies (no heartbeat 2 s) | Pixhawk lands (blind: may drift) |
| Battery 10.5 V / 10.2 V, radio lost | Pixhawk lands |

## 5. Laptop rehearsal (SITL)

```
sudo systemctl start docker
line/sim_line.sh --hover 20
line/sim_line.sh --line 200
line/sim_line.sh --line 200 --sim-blind 35,36     # markers hidden 1 s mid-line: holds, then continues (passed 2026-12-03)
line/sim_line.sh --line 200 --sim-blind 35,38     # hidden 3 s: lands (passed 2026-12-03)
docker rm -f pushpak-ap
```
