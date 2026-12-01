# Wiring sheet: Pushpak Vimaan

Every connection on the drone. Current hardware (2026-12-01, `Debug/Indoor_Autonomy_ArUco.md` §6.1): **Raspberry Pi 4 Model B**,
**one OV9281** board of the Arducam B0266 kit (no CamArray HAT), **no MTF-01**, **no IR projector**, optional **TF-Luna** (logged only). Pin numbers count from the
connector's pin 1 (red/marked wire). **⚠ CHECK** = confirm on the real part before powering it.

## 1. Power
| From | To | Wire / connector | Notes |
|---|---|---|---|
| 3S 3300 mAh 25C LiPo (XT60) | Pixhawk **power module** input (XT60) | XT60 | Power module ships with the Pixhawk 2.4.8 kit. |
| Power module output (XT60) | PDB / ESC power bus (450 frame bottom plate has PDB pads) | XT60 → PDB pads, 12–14 AWG | Solder to the frame's PDB. |
| Power module 6-pin cable | Pixhawk **POWER** port | 6-pin DF13 (in kit) | Pins: 1-2 VCC 5.3 V, 3 current sense, 4 voltage sense, 5-6 GND. Powers the Pixhawk only. |
| PDB pads (battery voltage) | **UBEC 5 V 5 A** input | 18–20 AWG, or XT60 Y-splitter before the power module | Fit the UBEC far from the compass/GPS mast. |
| UBEC output 5 V | **Raspberry Pi 4** GPIO **pins 2 + 4 (5 V)** and **pins 6 + 9 (GND)** | 4 Dupont leads, 20 AWG | ⚠ Measure 5.0–5.2 V with a meter **before** connecting the Pi (the Pi 4 needs up to 3 A). Two pins each way share the current. Pin 14 is kept for the TELEM2 ground and pin 30 for the TF-Luna ground (one plug per pin). |
| ESC battery leads (×4) | PDB pads | 14–16 AWG | Red = +, black = −. |

## 2. Motors and ESCs (ArduCopter quad X, `FRAME_CLASS 1`, `FRAME_TYPE 1`)
| Motor | Position | Spin | Pixhawk output | Prop |
|---|---|---|---|---|
| 1 | front right | **CCW** | MAIN OUT 1 | 10×4.5 CCW ("R"/no letter, check) |
| 2 | rear left | **CCW** | MAIN OUT 2 | 10×4.5 CCW |
| 3 | front left | **CW** | MAIN OUT 3 | 10×4.5 CW |
| 4 | rear right | **CW** | MAIN OUT 4 | 10×4.5 CW |

- **2212 1000KV motor → 30 A ESC:** 3 bullet wires, any order; **swap any two** to reverse the spin.
- **ESC signal cable** (3-pin servo plug) → MAIN OUT n: signal (white/yellow) to the **top** row (S), black/brown to the **bottom** row (−).
  **Remove/insulate the red (BEC) wire** on all four ESC plugs: the Pixhawk is powered by the power module, and paralleled ESC BECs fight each other.
- Check the order and spin with the QGC *Motors* page (or Mission Planner *Motor Test*: A = motor 1 … ). **Props are on: treat it as a live flight** (drone held down or tethered, everyone clear, kill switch in hand).
  The ArduCopter quad X order is the same as PX4's generic quad X, so the table is unchanged.

## 3. Pixhawk ports (Radiolink Pixhawk V3.0 = Pixhawk 2.4.8 layout)
DF13 6-pin TELEM pinout: **1 VCC 5 V, 2 TX (out), 3 RX (in), 4 CTS, 5 RTS, 6 GND**. Logic is 3.3 V.

| Pixhawk port | Connects to | Pins | Param |
|---|---|---|---|
| POWER | power module | 6-pin (see §1) | `BATT_MONITOR 4` (calibrate `BATT_VOLT_MULT` / `BATT_AMP_PERVLT`) |
| **TELEM2** | **Raspberry Pi 4 UART0** (`/dev/serial0`) | TELEM2 pin 2 TX → Pi **GPIO15 / RXD (pin 10)**; TELEM2 pin 3 RX ← Pi **GPIO14 / TXD (pin 8)**; TELEM2 pin 6 GND ↔ Pi **GND (pin 14)**. **Leave TELEM2 pin 1 (5 V) unconnected.** | TELEM2 = `SERIAL2`: `SERIAL2_PROTOCOL 2`, `SERIAL2_BAUD 921` |
| TELEM1 | *free*: optional SiK telemetry radio to QGC | radio's DF13 cable | TELEM1 = `SERIAL1`: `SERIAL1_PROTOCOL 2`, `SERIAL1_BAUD 57`. **Do not connect the TF-Luna here** (§6). |
| RC IN | FS-iA6B receiver **PPM** output | 3-pin servo cable: signal, 5 V, GND | Set PPM in the FS-i6X (§4) |
| MAIN OUT 1–4 | ESCs 1–4 | §2 | |
| SWITCH | safety switch (kit) | | Or `BRD_SAFETY_DEFLT 0` to disable it |
| BUZZER | buzzer (kit) | | |
| USB (micro) | laptop for QGC setup | | Bench only |

## 4. RC: FlySky FS-i6X + FS-iA6B receiver
- Bind the receiver (bind plug on B/VCC, hold BIND KEY while powering the TX).
- TX: *System → RX setup → Output mode → **PPM***. The FS-iA6B then outputs PPM on its **CH1/PPM** pin.
- Receiver CH1/PPM (signal, +, −) → Pixhawk RC IN (3-pin cable). The Pixhawk powers the receiver.
- TX *Functions setup → Aux. channels*: **CH5 = SwA** (kill switch), **CH6 = SwC** (3-position flight mode).
- Set the failsafe on the TX (*Functions setup → Failsafe*): throttle channel below `FS_THR_VALUE 975` on signal loss, so ArduCopter's RC failsafe (`FS_THR_ENABLE 3` Land) triggers. Check it in QGC by switching the TX off (USB power only, flight battery unplugged).

## 5. Companion computer and camera
| From | To | Cable | Notes |
|---|---|---|---|
| **One OV9281 board** (Arducam B0266 kit) | **Pi 4 CSI camera connector** | the kit's **15-pin ↔ 22-pin** FPC, 300 mm (22-pin end on the camera board) | No CamArray HAT. Contacts face the connector's contacts on both ends; lock both latches. Overlay `dtoverlay=ov9281,arducam` (`pi/setup_pi.sh`); check with `rpicam-still --list-cameras`. ⚠ CHECK first that a kit board works alone on the Pi 4 (`Debug/Indoor_Autonomy_ArUco.md` §6.1). |
| Camera mount | front of the frame | | **45° down, board turned 90° (portrait)**, ~12 cm above the gear bottom, 10 cm ahead of centre (`config/drone.yaml` `mono_camera`). |
| Pi 4 GPIO 14/15 (pins 8/10) | Pixhawk TELEM2 | §3 | `/dev/serial0` (= `ttyAMA0`, Bluetooth disabled), 921600 |
| Pi 4 cooler / fan | Pi 4 | | Fit before the first boot. |
| microSD | Pi 4 | | Clone it after setup (spare in the crash kit). |

## 6. Sensors not used for control
| Sensor | Connection | Use |
|---|---|---|
| **Benewake TF-Luna** (optional) | Pi 4 **UART3**: TF-Luna TX → Pi **GPIO5 (pin 29)**; TF-Luna RX ← Pi **GPIO4 (pin 7)**; GND → Pi **GND (pin 30)**; 5 V **spliced from the UBEC output**. TF-Luna pin 5 (config) open = UART mode. 115200 baud, `/dev/ttyAMA3` (some images: `ttyAMA1`). ⚠ CHECK the TF-Luna pinout on its label/datasheet. **Never the Pixhawk**: ArduPilot's MAVLink range finder would mix it with the vision range. | **Logged only** (`flight/main.py --tfluna /dev/ttyAMA3,115200`, `flight/tfluna.py`): a rough cross-check in 20 cm mode. Minimum range 0.2 m and ±6 cm, so it is no use at 10 cm. Brief: may not be the primary terrain measurement. |
| Ground truth | tape-measured marker map (`config/markers_course.yaml`) + side-view video | Clearance-tracking error for the report. |

No longer on the drone: the CamArray HAT and second OV9281 (stereo), the 850 nm IR projector (adds noise on the markers),
the MicoAir MTF-01 (not available). Their wiring is in the git history of this file.

## 7. Grounding and noise
- All grounds meet at the PDB/power module. The Pi ground and the Pixhawk ground are joined through the TELEM2 GND wire. Do not add a second ground loop.
- Keep the UBEC and ESC wires away from the CSI ribbon; route the ribbon along the frame arms' centre line, away from the props.
- Twist the ESC signal/ground pairs.
