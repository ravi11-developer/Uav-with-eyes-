# try: take off, move 1 m right, land (Raspberry Pi 4 Model B)

> **Out of date (2026-12-01): there is no MTF-01**, and this script needs it for position. Without optical flow,
> the drone's position comes from the ArUco markers (`flight/marker_position.py`, `Debug/Indoor_Autonomy_ArUco.md` §0).
> Use this only if the lab lends an optical-flow sensor. The Pi 4 pins below for the MTF-01 (UART3) are now the TF-Luna's.

[takeoff_right_land.py](takeoff_right_land.py) runs on the Pi 4 and flies the drone by itself in ArduCopter **GUIDED** mode:

1. take off to 1.0 m and hover 3 s
2. move **1.0 m to the drone's right** (right = its right side when it was armed; the heading does not change)
3. hover 3 s, then **LAND**; ArduCopter disarms by itself on the ground

There is no GPS indoors, so ArduPilot can only know its position from the **MicoAir MTF-01** optical flow.
The script reads the MTF-01 on a Pi UART and passes its flow **and** its ToF height to the Pixhawk.

> Note: the main project never sends the MTF-01 ToF to the Pixhawk (brief rule: ToF is not used for control).
> That is fine for this test, but **don't use this setup for the graded terrain run.**

---

## 0. Before you start

Do these first. They come from [Debug/Session_Report_2026-12-01.md](../Debug/Session_Report_2026-12-01.md):

- [ ] **Compass calibrated** (QGC → Vehicle Setup → Sensors → Compass). GUIDED uses the compass for heading.
- [ ] **Left-heavy roll fixed.** The drone must hover steadily in AltHold for 20–30 s.
- [ ] **Battery charged** to 12.4–12.6 V. The script refuses to arm below 11.1 V.
- [ ] A floor **with texture** (a mat, or tape patterns). Optical flow can't see a plain shiny floor.
- [ ] At least 2 m clear on the drone's right, 1.5 m above it, and nobody near the props.

---

## 1. Wiring (Pi 4; current wiring: [docs/wiring.md](../docs/wiring.md))

Pi 4 header pin numbers. Logic is 3.3 V on both links. **Battery unplugged while you wire.**

| From | To (Pi 4 pin) | Notes |
|---|---|---|
| Pixhawk **TELEM2** pin 2 (TX) | **pin 10** (GPIO15, RXD) | Pixhawk link, UART0 → `/dev/serial0` |
| Pixhawk **TELEM2** pin 3 (RX) | **pin 8** (GPIO14, TXD) | |
| Pixhawk **TELEM2** pin 6 (GND) | **pin 14** (GND) | **Leave TELEM2 pin 1 (5 V) unconnected** |
| MTF-01 **TX** | **pin 29** (GPIO5, UART3 RX) | MTF-01 link, UART3 |
| MTF-01 **RX** | **pin 7** (GPIO4, UART3 TX) | |
| MTF-01 **GND** | **pin 30** (GND) | |
| MTF-01 **VCC** | 5 V from the UBEC output | |
| UBEC **5 V** | **pins 2 + 4** | The Pi 4 needs up to 3 A. Measure 5.0–5.2 V first |
| UBEC **GND** | **pins 6 + 9** | |

The flight controller is a Radiolink Pixhawk V3.0. Check its TELEM2 pin order with a meter before you connect it (pin 1 = 5 V).

**MTF-01 settings** (MicoAssistant, over USB): output protocol **MAVLink**, baud **115200**.
Mount it under the frame with the lens pointing down and its arrow pointing to the drone's front.

---

## 2. Pixhawk parameters (QGC, battery unplugged, USB only)

QGC → Vehicle Setup → Parameters. Type each name in the search box and set the value.
The "now" column is what the board had on 2026-12-01.

**Round 1.** Set these, then **reboot** the Pixhawk (Tools → Reboot Vehicle):

| Parameter | Set to | Now | Why |
|---|---|---|---|
| `SERIAL2_PROTOCOL` | 2 | 2 | MAVLink 2 on TELEM2 |
| `SERIAL2_BAUD` | **921** | 57 | 921600 baud to the Pi |
| `FLOW_TYPE` | **5** | 0 | Flow arrives over MAVLink |
| `RNGFND1_TYPE` | **10** | 0 | Rangefinder (MTF-01 ToF) arrives over MAVLink |
| `GPS1_TYPE` | **0** | 1 | No GPS |
| `EK3_SRC1_POSXY` | **0** | 3 | Position: none (it comes from integrating the flow) |
| `EK3_SRC1_VELXY` | **5** | 3 | Horizontal speed: optical flow |
| `EK3_SRC1_POSZ` | 1 | 1 | Height: barometer |
| `EK3_SRC1_VELZ` | **0** | 3 | Vertical speed: none |
| `EK3_SRC1_YAW` | 1 | 1 | Heading: compass |
| `WP_RFND_USE` | **0** | 1 | Take-off height is measured from the arming point |
| `SURFTRAK_MODE` | **0** | 1 | AltHold keeps the baro height (same as the main project) |
| `WP_SPD` | **0.5** | 10 | Slow, gentle moves (m/s) |
| `WP_SPD_UP` | **0.5** | 2.5 | Climb speed |
| `WP_SPD_DN` | **0.3** | 1.5 | Descent speed |
| `WP_ACC` | **1.0** | | Gentle acceleration |
| `LAND_SPD_MS` | **0.3** | 0.5 | Soft touch-down |
| `FS_THR_ENABLE` | **3** | 1 | Radio lost → **Land**. Leaving it at 1 (RTL) would make the drone climb to 15 m indoors |
| `BATT_FS_LOW_ACT` | **1** | 0 | Low battery (10.5 V) → Land |

**Round 2.** After the reboot these new parameters exist. Set them and reboot again:

| Parameter | Set to | Why |
|---|---|---|
| `FLOW_ORIENT_YAW` | 0 | MTF-01 arrow points forward |
| `FLOW_POS_X` / `FLOW_POS_Y` | -0.05 / -0.036 | MTF-01 position from the centre (m, + = forward / right). Measure yours |
| `RNGFND1_ORIENT` | 25 | Pointing down |
| `RNGFND1_MIN` / `RNGFND1_MAX` | 0.05 / 4.0 | Range used (m) |
| `RNGFND1_GNDCLR` | **measure** | MTF-01 lens to floor when the drone stands on its legs (≈ 0.10 m) |
| `RNGFND1_POS_X` / `RNGFND1_POS_Y` | -0.05 / -0.036 | Same place as the flow sensor |

Don't change the RC mode switch. It is `FLTMODE1–3` = Stabilize (switch down) and `FLTMODE4–6` = AltHold (switch up).
That is your takeover switch (step 6).

---

## 3. Set up the Raspberry Pi 4 (once)

1. On the laptop, use **Raspberry Pi Imager**: *Raspberry Pi OS Lite (64-bit)* (Bookworm). Open the settings (gear icon) to set the
   hostname (e.g. `pushpak`), user and password, Wi-Fi, and **enable SSH**. Flash the SD card and boot the Pi.
2. Log in from the laptop: `ssh <user>@pushpak.local`
3. Turn on the UARTs (serial console off, serial hardware on, Bluetooth moved off UART0, UART3 on):

   ```bash
   sudo apt update && sudo apt install -y python3-venv tmux
   sudo raspi-config nonint do_serial_cons 1      # no login shell on the serial port
   sudo raspi-config nonint do_serial_hw 0        # serial hardware on
   printf '\n[all]\nenable_uart=1\ndtoverlay=disable-bt\ndtoverlay=uart3\n' | sudo tee -a /boot/firmware/config.txt
   sudo systemctl disable hciuart
   sudo usermod -aG dialout $USER
   sudo reboot
   ```

   `disable-bt` gives the good UART (PL011) on pins 8/10 to the Pixhawk instead of Bluetooth.
4. After the reboot, find the ports:

   ```bash
   ls -l /dev/serial0 /dev/ttyAMA*
   ```

   - `/dev/serial0 -> ttyAMA0` is the **Pixhawk** (the script's default `--url /dev/serial0,921600`).
   - The other `ttyAMA` device is the **MTF-01** on UART3. It is usually **`/dev/ttyAMA3`**; some images name it `/dev/ttyAMA1`.
     Use that name in every command below.
5. Copy this folder from the laptop and install pymavlink:

   ```bash
   # on the laptop, in the repo folder:
   scp -r try <user>@pushpak.local:~/
   # on the Pi:
   python3 -m venv ~/try/.venv
   ~/try/.venv/bin/pip install pymavlink
   ```

---

## 4. Test the Pixhawk link (battery unplugged)

Power the Pixhawk from the laptop's USB. Power the Pi from its own USB-C supply, and **unplug the UBEC leads from the Pi's
header first** so the Pi doesn't push power back into the UBEC.

```bash
cd ~/try
.venv/bin/python takeoff_right_land.py --mtf01 /dev/ttyAMA3,115200 --check --check-time 15
```

Expect `connected to system 1` and lines like `STABILIZE disarmed ...`. The `NOT ready` list at the end is normal here
(no battery, so no MTF-01 power and no voltage). `--check` **never arms**.

---

## 5. Sensor check with the battery (props on, kill switch ON)

Plug the UBEC leads back in, put the **kill switch ON** (SwA, motors can't arm), then plug in the battery.
The Pi now boots from the UBEC. SSH in and run:

```bash
cd ~/try
.venv/bin/python takeoff_right_land.py --mtf01 /dev/ttyAMA3,115200 --check
```

Hold the drone by the frame, away from the props:

- `flow` should be about **50/s** with quality `q` well above 0, and `tof` should match the height of the MTF-01 above the floor.
  Lift the drone and check that `tof` grows.
- Then carry it slowly **1 m to its right** at waist height. If `right` goes to about **+1.0**, flow and compass agree.
  If `right` stays at 0 while disarmed, ArduPilot is probably not using the flow on the ground. That is not an error;
  step 6 is the real test. If it goes **negative** or shows up in `fwd`, `FLOW_ORIENT_YAW` or the sensor mounting is wrong. Fix it before flying.
- The run ends with `READY to fly`, or a list of what is missing.

---

## 6. Fly

**Pilot setup for every run.** Mode switch (SwC) **down = Stabilize**. **Throttle stick centred.** Kill switch **OFF**, thumb ready.
The script switches to GUIDED by itself. **To take over at any time, flip SwC up to AltHold.** The centred throttle then holds
the height. The script sees the mode change and stops sending commands. Use the kill switch only in an emergency; it drops the drone.

Always run it inside **tmux**. If the Wi-Fi/SSH drops, the script keeps running (otherwise it would die and leave the drone hovering):

```bash
tmux new -s fly          # reattach after a drop with: tmux attach -t fly
cd ~/try
```

**Stage 1: take off, hover, land (no move):**

```bash
.venv/bin/python takeoff_right_land.py --mtf01 /dev/ttyAMA3,115200 --dist 0
```

It checks the sensors, prints the plan and waits until you type **`GO`** and press Enter. Watch the hover. If it drifts more than
~0.5 m or starts circling, take over with AltHold. Do stage 2 only when stage 1 holds within ~0.2–0.3 m.

**Stage 2: the full test:**

```bash
.venv/bin/python takeoff_right_land.py --mtf01 /dev/ttyAMA3,115200
```

Options: `--alt 0.8` (take-off height, 0.5–1.5 m), `--dist 1.0` (0–2 m), `--min-volt 11.1`.
**Ctrl+C** during the flight switches the drone to LAND.

Each run prints status lines (`fwd / right / up` in metres from the take-off spot) and saves `flight_<date>_<time>.csv` in `~/try`
(time, phase, mode, position, heading, ToF, voltage). After a flight, download the Pixhawk `.bin` log too (as in the Debug reports).

---

## 7. If something goes wrong

| Message / behaviour | What to check |
|---|---|
| `no heartbeat on /dev/serial0` | TX/RX swapped; `SERIAL2_BAUD 921` and reboot; `ls -l /dev/serial0` shows `ttyAMA0` (needs `disable-bt`); log out and in again after `usermod` |
| `MTF-01 flow 0/s` | Wrong port (`ttyAMA3` vs `ttyAMA1`); TX/RX swapped; MTF-01 not set to MAVLink 115200; MTF-01 not powered |
| `no MTF-01 ToF range` | MTF-01 too close to the floor or out of range; ToF output off in MicoAssistant |
| `EKF has no relative horizontal position` | Both parameter rounds done and rebooted? Wait ~30 s after power-up; textured floor; compass calibrated |
| `[AP] PreArm: ...` / `arming refused` | Read the PreArm text. The kill switch is a common cause |
| `ArduPilot refused mode GUIDED` | No position estimate yet (same as the EKF line above) |
| Drifts, circles (toilet-bowl), or moves the wrong way | Take over. Check the compass calibration, `FLOW_ORIENT_YAW`, the sensor position and the floor texture |
| `target not reached in 20 s` | The script lands where it is. Check the flow quality and the CSV log |
