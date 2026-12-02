# RUN: fly the drone with mocap (take off, move 20 cm, come back, land)

All coordinates are **Motive global: X, Y (height), Z, in cm** (no drone-relative frame).

```
Motive PC ──LAN cable──> laptop ──Wi-Fi "xyz"──> Raspberry Pi ──USB──> Pixhawk (ArduCopter 4.7.3)
 cameras, 120 Hz        vansh/mocap_relay.py     vansh/mocap_nav.py
                        (forwards positions)     (sends position to the Pixhawk at 50 Hz, flies the path,
                                                  runs the safety checks)
```

The laptop never talks to the Pixhawk. It forwards the mocap to the Pi; the Pi feeds the Pixhawk and flies.

| Thing | Value (2026-12-02) |
|---|---|
| Motive PC (on the LAN cable) | `10.42.0.81` (laptop wired profile "Profile 2" gives it this by DHCP) |
| Laptop on Wi-Fi "xyz" | `10.186.75.253` |
| Pi | `10.186.75.19` / `raspberrypi.local`, user `<pi-user>` |
| Pixhawk on the Pi | USB, `/dev/ttyACM0` |
| Python on the Pi | `~/mavenv/bin/python` (system `python3` has no pymavlink) |

## Switches (FlySky FS-i6X)

- **SwA (ch5) = motor emergency stop.** Motors stop at once; the drone drops.
- **SwC (ch6) = mode.** Up = **Stabilize** (manual), middle = **Loiter**, down = **Guided**.
  Flipping to Guided is the start signal for the script.
- Loiter / Guided work **only while the mocap is running** (no GPS, compass off). Without mocap only Stabilize
  flies, so the pilot must be able to fly Stabilize.

---

## 0. Rehearse in the simulator (laptop, optional but recommended)

Docker must be running (`sudo systemctl start docker`). Same parameter file as the real Pixhawk:

```
cd ~/Documents/5_sem/UAV/pushpak-vimaan-terrain-clearance
vansh/sim_nav.sh --hover 15 --height 50
vansh/sim_nav.sh --a=79,60,139 --b=79,60,119 --speed 10       # the 20 cm move below
docker rm -f pushpak-ap                                         # stop the simulator afterwards
```

Results on 2026-12-02: hover, A→B (224 cm) and the 20 cm move all `RESULT: DONE`, ≤ 4 cm from the path.
Killing the script mid-hover: ArduPilot switched to LAND after 1.3 s (GCS failsafe) and landed.
If arming is refused with `Accels/Gyros inconsistent`: that is the simulator; run again without `KEEP=1`.

## 1. Before you start

- [ ] Battery charged, at least **12.3 V** (3S)
- [ ] Props tight, correct direction
- [ ] USB cable Pi ↔ Pixhawk taped down; LAN cable Motive PC ↔ laptop plugged in
- [ ] Nobody inside the room
- [ ] Pilot: transmitter on, **SwA = run**, **SwC = Stabilize (up)**, **throttle at the bottom**, transmitter in
      hand the whole flight

## 2. Start the mocap (laptop, terminal 1)

On the Motive PC, **Streaming** pane: Broadcast Frame Data **On**, Local Interface **10.42.0.81**, Rigid Bodies
**On**, Up Axis **Y Up**, Transmission **Multicast**. One rigid body for the drone; note its **Streaming ID**.

```
cd ~/Documents/5_sem/UAV/pushpak-vimaan-terrain-clearance
nmcli connection up "Profile 2"
ping -c2 10.42.0.81
python3 vansh/mocap_relay.py --server 10.42.0.81 --multicast --pi 10.186.75.19
```

Expect `forwarding ~120 packets/s | rigid body IDs [<ID>] | not tracked 0`. Leave it running.

- `ping` fails → check the cable (`ip -br link`: `enp46s0` must not say `NO-CARRIER`) and `ip neigh` for the
  Motive PC's address.
- Always pass `--pi 10.186.75.19`: the script's built-in fallback is the old network's address.

## 3. Place the drone, see where it is (Pi, terminal 2)

Put the drone near the middle of the room. **Plug in the battery**, then stay clear of the props.

```
ssh <pi-user>@raspberrypi.local
cd ~/pushpak-vimaan-terrain-clearance
~/mavenv/bin/python vansh/mocap_nav.py --listen --id <ID> --pixhawk /dev/ttyACM0 --check
```

`--check` **never arms**. It prints the live position 5 times a second:

```
mocap 100 Hz | drone X 60.2 Y 12.1 Z -20.4 cm yaw 3.1 | EKF off by 0.4 cm ... | STABILIZE | OK
```

1. Wait for **`OK`** and **EKF off by < 2 cm**. (`WAIT: ...` says what is not ready yet.)
2. Write down **X₀** and **Z₀**: the start spot.
3. Find **"left"**: slide the drone by hand about 20 cm to the pilot's left and see whether **Z** (or X) goes
   **up or down**. Put it back on the start spot.
4. **Ctrl+C.** (Only one program can listen for the mocap on the Pi at a time.)

Points must lie inside the measured room (`vansh/room.json`) with 30 cm margin:

| Axis | Allowed |
|---|---|
| X | −10 … 130 cm |
| Z | −116 … 74 cm |
| Y (height) | 43 … 103 cm |

Outside this, the script refuses to fly and says why.

## 4. Fly (same Pi terminal)

Example: left made **Z go up**, start spot **X₀ = 60, Z₀ = −20**:

```
~/mavenv/bin/python vansh/mocap_nav.py --listen --id <ID> --pixhawk /dev/ttyACM0 --speed 10 --a=60,60,0 --b=60,60,-20
```

- `--a` = 20 cm left at 60 cm height (Z₀ + 20; use Z₀ − 20 if left made Z go down)
- `--b` = back above the start spot; it lands there
- Always write `--a=` / `--b=` with `=`, or negative numbers are read as options

Sequence:

1. The script checks everything and prints the **PLAN**. Read it.
2. The operator types **`go`**.
3. The **pilot flips SwC down to Guided**.
4. Arms → climbs to ~60 cm → 20 cm left → holds 3 s → back → holds 3 s → lands (~20 s in the air).
5. `Disarmed` / `RESULT: DONE`. Then **SwA = stop**, unplug the battery, Ctrl+C the relay.

Other flights with the same command:

```
... --check                          # bench check, never arms
... --hover 20 --height 50           # take off, hover 20 s at Y = 50 cm, land
... --a=X,Y,Z --b=X,Y,Z              # fly to A, hold, straight to B, hold, land at B (max 30 cm/s, default 15)
```

## 5. If something goes wrong

| What you see | Who / what acts |
|---|---|
| Wobbling or drifting, still controllable | Pilot: **SwC up = Stabilize**, fly it down with the throttle |
| Heading for a wall or a person | Pilot: **SwA = motor stop** (it drops) |
| Mocap stops 0.3 s, leaves the room, > 50 cm off the path, EKF ≠ mocap by 30 cm, Ctrl+C | Script lands it |
| Pi crashes / Wi-Fi drops (no heartbeat 2 s) | Pixhawk lands. Without the Pi there is also no mocap, so it lands blind and may drift ~20 cm: keep the margins |
| Radio lost | Pixhawk lands (**still to be tested on the real receiver**: transmitter off, battery unplugged, expect `Radio Failsafe`) |
| Battery 10.5 V / 10.2 V | Pixhawk lands |

## 6. What to watch and where the logs are

**Live (Pi terminal):** each line shows mocap rate, X/Y/Z, EKF error, mode, phase. Lines starting with `[AP]`
are the Pixhawk's own messages (pre-arm errors, failsafes). After landing it prints the distance from the path
(mean / max) for each phase.

**Script log (one per run, on the Pi):** `~/pushpak-vimaan-terrain-clearance/vansh/logs/nav_<date>_<time>.csv`

Columns: `t_s, phase, mode, armed, mocap_X/Y/Z_cm, ekf_X/Y/Z_cm, target_X/Y/Z_cm`. Copy to the laptop:

```
scp <pi-user>@raspberrypi.local:~/pushpak-vimaan-terrain-clearance/vansh/logs/nav_*.csv vansh/logs/
```

**Pixhawk log (SD card):** full log (vibration, motors, EKF, battery), recorded even while disarmed
(`LOG_DISARMED 1`). Download over USB after the flight, with the script stopped (Mission Planner / QGC, or
MAVProxy `log list` / `log download`). Check vibration and set `VISO_DELAY_MS` to the packet age the script
reports.

## 7. Known state of the Pixhawk (2026-12-02)

- Parameters = `vansh/params_mocap_nav.parm`, all values verified on the board.
- RC checked: 8 channels, sticks within calibration, SwA e-stop and SwC modes work.
- Fake mocap through laptop → Wi-Fi → Pi → Pixhawk: 98–100 Hz, EKF within 0.5 cm, `VisOdom` pre-arm cleared.
- Remaining pre-arm messages with the battery unplugged: `Battery 1 low voltage failsafe` (expected).
- Safety switch is disabled (`BRD_SAFETY_DEFLT 0`): arming is the only barrier. Props are always on.
- Battery voltage reading not yet checked against a multimeter.
