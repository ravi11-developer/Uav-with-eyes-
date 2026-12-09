# Hover over the markers: the two commands

Drone and markers on the same surface, markers `line/markers_box.yaml` (ids 0-6). The camera is at the Pixhawk's
**tail**: the Pixhawk's arrow points back towards the start, yaw reads ~180, the drone flies tail-first.

Open a terminal on the Pi first (password `<pi-user>`):

```bash
ssh <pi-user>@raspberrypi.local
cd ~/pushpak-vimaan-terrain-clearance
```

## Switches (FlySky FS-i6X)

| Switch | Position | Meaning |
|---|---|---|
| **SwA** (ch5) | STOP (~2000) | motor emergency stop: motors cannot spin |
| | RUN (~1000) | motors allowed |
| **SwC** (ch6) | up (~1000) | **STABILIZE**: pilot flies by hand (safe takeover, no camera needed) |
| | middle (~1500) | LOITER |
| | down (~2000) | **GUIDED**: the script flies (start signal) |

See them live (Ctrl+C to stop): `.venv/bin/python tools/rc_switches.py`

## Live camera on the laptop

`line_nav.py` (check and flight) streams the camera while it runs. On the laptop (same Wi-Fi), open in the browser:

**http://raspberrypi.local:8000/** (or `http://<Pi IP>:8000/`)

Green box = marker used for the position, red = seen but not used; the top line shows markers, x/y/z, yaw, or
`NO POSE`. `--stream 0` turns it off. Stop `tools.bench_aruco` first: it uses the same camera and port.

## 1. Check (never arms)

Battery in, **SwA = STOP**, **SwC = up (STABILIZE)**, throttle fully down, drone on the start spot with the camera
looking along the markers.

```bash
.venv/bin/python line/line_nav.py --check --map line/markers_box.yaml
```

Let it run ~20 s. Every line must end in **`OK`**:

| Reading | Good |
|---|---|
| camera / pose | >= 12 poses/s (about 30) |
| markers | >= 2 |
| drone x / y / z | y within 8 cm, **z ~0** (within 3 cm) |
| yaw | **~180** (camera at the tail) |
| EKF off | < 3 cm, yaw < 5 deg |
| IMU-camera tilt | roll and pitch < 4 deg |

Tilt test: while it runs, lift the tail a few cm and tip the drone left/right by hand. The IMU-camera tilt must stay
under 4 deg. If it grows to about double the tilt, the camera direction is wrong: do not fly.

If it says `EKF height offset ... too big: reboot the Pixhawk` or shows a stuck battery failsafe:

```bash
.venv/bin/python tools/reboot_fc.py /dev/ttyACM0,115200
```

then wait 20 s and run the check again. Ctrl+C to stop the check.

## 2. Hover (10 s at 15 cm)

Before: **SwC = up (STABILIZE)** (if it is already in GUIDED the script takes off as soon as you type `go`),
**SwA = STOP**, throttle down, everybody behind the pilot. Pilot stands where the drone's **nose points away**.

```bash
.venv/bin/python line/line_nav.py --hover 10 --map line/markers_box.yaml
```

1. Wait for the lines to end in **`OK`** and for the **PLAN** to be printed.
2. Pilot: **SwA -> RUN** (throttle stays down).
3. Type **`go`**, Enter. It prints `>>> PILOT: flip SwC to GUIDED to start <<<`.
4. Pilot: throttle to **~1/3** (hover point, for a Stabilize takeover), then **SwC down (GUIDED)**.
5. The drone: `Armed` (props idle) -> `Taking off to 15 cm` (climbs straight up, 1-3 s) -> `At 15 cm. Path: hover 10 s`
   (holds; watch `off setpoint`, should stay < 5-10 cm) -> `Path done. Landing.` (straight down) -> `Disarmed.`
6. At `RESULT: DONE`: **SwC up**, **throttle fully down**, **SwA = STOP**, unplug the battery.

The log is in `line/logs/line_<date>.csv`.

## 3. Out and back (20 cm: forward to near the last marker, back to the start, land)

Same start as the hover (check first, same switch sequence).

```bash
.venv/bin/python line/line_nav.py --line end --back --height 20 --end-margin 30 --map line/markers_box.yaml
```

Take off to 20 cm -> hold 3 s -> fly tail-first along the markers at 5 cm/s to x ~40 cm -> hold 3 s -> fly back
to the start -> hold -> land. About 45 s in the air.

- The camera looks **ahead** (tail-first), so the drone cannot fly over the last marker: it needs 2+ markers in
  front of the lens. `--end-margin 30` turns 35 cm before the last marker (x 75) with 2-3 markers still in view;
  20 is the minimum (turns at x 50, only 2 markers). Longer flight = more markers on the course.
- The script lands by itself if the drone passes `last marker - end-margin` (x 45 cm here).
- Options: `--speed 5` (cm/s), `--hold 3` (s at each end).

## 4. Terrain: constant clearance over the boxes (`line/markers_terrain.yaml`)

Drone on the **6 cm start platform** pushed against the long box, centre 15 cm before marker 0, camera looking
along the boxes. The check must read **z ~6** (the platform), not 0.

```bash
.venv/bin/python line/line_nav.py --check --map line/markers_terrain.yaml
.venv/bin/python line/line_nav.py --map line/markers_terrain.yaml --line end --back --height 15 --speed 4 --end-margin 30
```

`--height` (or `--clearance`) = landing gear above whatever is below, kept the same over every box. The PLAN
prints the planned height (above the floor) every 10 cm. Other options: `--speed` (cm/s), `--climb-rate` (cm/s at a
step, default 5), `--edge-margin` (cm beyond the footprint where a higher box already counts, default 5), `--hold`,
`--end-margin`, `--max-height` (default: highest planned height + 20 cm).

- The climb starts **before** each step so the whole frame is high enough when it reaches the edge; it comes down
  only after the frame has passed. Over the short orange box (20 cm, shorter than the drone) it is already at the
  middle box's height.
- With markers only up to the tall box, the flight turns at x ~117 cm (over the middle box). To fly over the tall
  box: 3 markers on the floor after it (x 170, 180, 190 cm, ids 14-16), added to the map.
- Lands by itself also when the gear is within 4 cm of the surface below for 0.3 s, or 25 cm above the plan for 0.5 s.

## If something goes wrong

| You see | Do |
|---|---|
| Heads for someone/something, flips, climbs past ~30 cm | **SwA -> STOP** (drops from 15 cm: fine) |
| Slow drift or wobble, controllable | **SwC up** (STABILIZE), lower the throttle slowly below 1/3, land, throttle fully down, SwA = STOP |
| `Arming refused` or `take-off did not settle` | SwA = STOP first, then read the message |
| Lines say `WAIT` before take-off | Ctrl+C: still on the ground, never armed |

The script also lands by itself if the markers are lost for 1.5 s, the drone is 25 cm from its setpoint sideways, along the line or below it (above it: 25 cm over the plan for 0.5 s), or above
50 cm. The Pixhawk lands if the Pi stops for 2 s, the radio is lost, or the battery drops to 10.5 V.

Disarm by hand (on the ground only): throttle fully down + yaw left (left stick down-left) for ~2 s.
