# Wiring sheet: Pushpak Vimaan

Every connection on the drone, from the component list (CHAT_SUMMARY §3). Pin numbers count from the
connector's pin 1 (red/marked wire). **⚠ CHECK** = confirm on the real part before powering it.

## 1. Power
| From | To | Wire / connector | Notes |
|---|---|---|---|
| 3S 3300 mAh 25C LiPo (XT60) | Pixhawk **power module** input (XT60) | XT60 | Power module ships with the Pixhawk 2.4.8 kit. |
| Power module output (XT60) | PDB / ESC power bus (450 frame bottom plate has PDB pads) | XT60 → PDB pads, 12–14 AWG | Solder to the frame's PDB. |
| Power module 6-pin cable | Pixhawk **POWER** port | 6-pin DF13 (in kit) | Pins: 1-2 VCC 5.3 V, 3 current sense, 4 voltage sense, 5-6 GND. Powers the Pixhawk only. |
| PDB pads (battery voltage) | **UBEC 5 V 5 A** input | 18–20 AWG, or XT60 Y-splitter before the power module | Fit the UBEC far from the compass/GPS mast. |
| UBEC output 5 V | **Raspberry Pi 5** GPIO **pins 2 + 4 (5 V)** and **pins 6 + 9 (GND)** | 4 Dupont leads, 20 AWG | ⚠ Measure 5.0–5.2 V with a meter **before** connecting the Pi. Two pins each way share the current. Pin 14 is kept for the TELEM2 ground (one plug per pin). With GPIO power the Pi 5 limits its USB ports to 600 mA (fine: cameras use CSI). |
| ESC battery leads (×4) | PDB pads | 14–16 AWG | Red = +, black = −. |

## 2. Motors and ESCs (PX4 quad X, *Generic Quadcopter*, `SYS_AUTOSTART 4001`)
| Motor | Position | Spin | Pixhawk output | Prop |
|---|---|---|---|---|
| 1 | front right | **CCW** | MAIN OUT 1 | 10×4.5 CCW ("R"/no letter, check) |
| 2 | rear left | **CCW** | MAIN OUT 2 | 10×4.5 CCW |
| 3 | front left | **CW** | MAIN OUT 3 | 10×4.5 CW |
| 4 | rear right | **CW** | MAIN OUT 4 | 10×4.5 CW |

- **2212 1000KV motor → 30 A ESC:** 3 bullet wires, any order; **swap any two** to reverse the spin.
- **ESC signal cable** (3-pin servo plug) → MAIN OUT n: signal (white/yellow) to the **top** row (S), black/brown to the **bottom** row (−).
  **Remove/insulate the red (BEC) wire** on all four ESC plugs: the Pixhawk is powered by the power module, and paralleled ESC BECs fight each other.
- Check the spin with QGC *Motors* test, **props off**.

## 3. Pixhawk 2.4.8 ports
DF13 6-pin TELEM pinout: **1 VCC 5 V, 2 TX (out), 3 RX (in), 4 CTS, 5 RTS, 6 GND**. Logic is 3.3 V.

| Pixhawk port | Connects to | Pins | Param |
|---|---|---|---|
| POWER | power module | 6-pin (see §1) | `BAT_N_CELLS 3` |
| **TELEM2** | **Raspberry Pi 5 UART0** | TELEM2 pin 2 TX → Pi **GPIO15 / RXD (pin 10)**; TELEM2 pin 3 RX ← Pi **GPIO14 / TXD (pin 8)**; TELEM2 pin 6 GND ↔ Pi **GND (pin 14)**. **Leave TELEM2 pin 1 (5 V) unconnected.** | `MAV_1_CONFIG 102`, `SER_TEL2_BAUD 921600`, `MAV_1_MODE 2` |
| **TELEM1** | **MicoAir MTF-01** (UART, MAVLink) | TELEM1 pin 1 5 V → MTF-01 VCC; pin 2 TX → MTF-01 RX; pin 3 RX ← MTF-01 TX; pin 6 GND → MTF-01 GND | `MAV_0_CONFIG 101`, `SER_TEL1_BAUD 115200` (see px4/PARAMS_NOTES.md for the ToF rule) |
| RC IN | FS-iA6B receiver **PPM** output | 3-pin servo cable: signal, 5 V, GND | Set PPM in the FS-i6X (§4) |
| MAIN OUT 1–4 | ESCs 1–4 | §2 | |
| SWITCH | safety switch (kit) | | Or `CBRK_IO_SAFETY 22027` to disable |
| BUZZER | buzzer (kit) | | |
| USB (micro) | laptop for QGC setup | | Bench only |
| ADC 6.6V | *optional* Sharp GP2Y0A41SK0F output | 3-pin: 5 V? / signal / GND ⚠ CHECK the port pinout | Ground truth only (§6) |

## 4. RC: FlySky FS-i6X + FS-iA6B receiver
- Bind the receiver (bind plug on B/VCC, hold BIND KEY while powering the TX).
- TX: *System → RX setup → Output mode → **PPM***. The FS-iA6B then outputs PPM on its **CH1/PPM** pin.
- Receiver CH1/PPM (signal, +, −) → Pixhawk RC IN (3-pin cable). The Pixhawk powers the receiver.
- TX *Functions setup → Aux. channels*: **CH5 = SwA** (kill switch), **CH6 = SwC** (3-position flight mode).
- Set the failsafe on the TX (*Functions setup → Failsafe*) so the PX4 RC-loss failsafe (`NAV_RCL_ACT 3` Land) is triggered.

## 5. Companion computer and vision
| From | To | Cable | Notes |
|---|---|---|---|
| Left OV9281 board (Arducam B0266) | CamArray HAT camera port **A** | 22-pin → 22-pin FPC, **~30 cm** (the kit's 150 mm cables are likely too short) | Contacts face the connector's contacts; lock the latch. Left = port A is the convention our code assumes (`camera/arducam.py`). |
| Right OV9281 board | CamArray HAT camera port **B** | 22-pin → 22-pin, ~30 cm | |
| CamArray HAT output | **Pi 5 CAM1** connector | 22-pin → 22-pin, 300 mm (in kit) | Overlay `dtoverlay=arducam-pivariety` (CAM1 default). Use `,cam0` for CAM0. |
| Pi 5 GPIO 14/15 | Pixhawk TELEM2 | §3 | |
| 850 nm IR dot projector | 5 V + GND **spliced from the UBEC output** (the Pi header pins are all taken) | 2-wire, solder + heat-shrink | ⚠ CHECK the projector's voltage and current. For on/off tests, switch it with a logic-level MOSFET on GPIO17. |
| Pi 5 active cooler | Pi 5 fan header | | Fit before the first boot. |
| 64 GB microSD | Pi 5 | | Clone it after setup (spare in the crash kit). |

## 6. Sensors not used for control
| Sensor | Connection | Use |
|---|---|---|
| MicoAir MTF-01 optical flow + ToF | TELEM1 (§3). Mounted under the **rear-left corner** of the bottom plate (battery is at the centre), away from the IR dot pattern, which moves with the drone and would read as zero flow. `EKF2_OF_POS_X -0.05`, `EKF2_OF_POS_Y -0.036` | Flow: position hold. **ToF: logged only, never fused** (brief rule). |
| Sharp GP2Y0A41SK0F (4–30 cm), optional | 5 V, GND, analog out → Pixhawk ADC 6.6V | Ground truth only, if the TA allows. Mount it on the landing gear **6–8 cm above the gear bottom** (in 20 cm mode the frame is beyond its 30 cm range). Output ≈ 0.3–3.1 V. ⚠ PX4 has no driver for it: log `adc_report` (add it to the logger topics) and convert offline. |

## 7. Grounding and noise
- All grounds meet at the PDB/power module. The Pi ground and the Pixhawk ground are joined through the TELEM2 GND wire. Do not add a second ground loop.
- Keep the UBEC and ESC wires away from the CSI ribbons; route the ribbons along the frame arms' centre line, away from the props.
- Twist the ESC signal/ground pairs.
