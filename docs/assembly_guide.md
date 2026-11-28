# Assembly guide (text version)

The visual HTML guides (`docs/assembly/`) follow these same steps with drawings. Parts are from the final component list.
Tools: hex keys (M3/M4), soldering iron + 60/40 solder, heat-shrink, multimeter, zip ties, double-sided foam tape, Loctite (blue).

## 1. Frame (450-class)
1. Bottom plate (with PDB pads) up. Solder the **XT60 lead of the power module output** and the **4 ESC power leads** to the PDB pads (+/−). Add a 2-wire lead for the **UBEC** input. Check for shorts with the multimeter (+ to −: no beep).
2. Fit the 4 arms between the plates: **red arms front** (if coloured), **M2.5 × 6** screws (24 in the usual 450 kit; M3 × 8 are for the motors) with blue Loctite, finger-tight then ¼ turn.
3. Fit the **3D-printed tall landing gear (~12 cm, rounded skids)** under the bottom plate with M3×25 screws. Check the drone stands level.

## 2. Motors and ESCs
1. Each **2212 1000KV** motor: 4× M3 screws through the arm motor mount. Screws must not touch the windings (spin by hand: smooth).
2. Motor layout (quad X, viewed from above, front up): **M1 front-right CCW, M2 rear-left CCW, M3 front-left CW, M4 rear-right CW**.
3. ESCs (30 A) zip-tied under the arms. Connect the 3 motor wires (bullets). The spin is fixed later by swapping two wires.
4. ESC signal leads to the centre. **Remove or insulate the red BEC wire** on each ESC servo plug.

## 3. Flight controller (Pixhawk 2.4.8)
1. Mount on the top plate centre with the anti-vibration foam (or 4 damping balls), **arrow pointing forward**.
2. ESC signal leads → MAIN OUT 1–4 (signal on top, ground on the bottom row). Motor number = output number.
3. Power module 6-pin → POWER port. Buzzer → BUZZER, safety switch → SWITCH.
4. FS-iA6B receiver on the top plate, antennas at 90° to each other, away from carbon/metal. PPM/CH1 → RC IN.
5. MTF-01 **under the rear-left corner** of the bottom plate (the battery takes the centre), lens facing down, unobstructed, away from the IR dot pattern. Cable to the **Pi 5 UART2** (GPIO4/5, pinout `docs/wiring.md`), never to the Pixhawk.

## 4. Power for the Pi
1. UBEC 5 V 5 A: input from the PDB lead, output to the Pi header (**pins 2 + 4 = 5 V, pins 6 + 9 = GND**). **Measure 5.0–5.2 V before connecting the Pi.** Splice the IR projector's 5 V/GND onto the UBEC output.
2. Route the UBEC away from the Pixhawk (magnetic and electrical noise).

## 5. Raspberry Pi 5 + Arducam stereo
1. Fit the **active cooler** to the Pi 5. Flash the microSD (Raspberry Pi OS Bookworm 64-bit), run `pi/setup_pi.sh`.
2. Mount the Pi on the top plate (standoffs or foam tape), USB-C side towards the back.
3. Mount the **CamArray HAT** next to the Pi (M2.5 standoffs). HAT → Pi **CAM1** with the 300 mm 22-pin cable.
4. Camera mount: the **3D-printed 60° wedge** (`~/UAV-junk/camera-mount/` STLs) at the front, under the top plate, so the cameras look **60° below horizontal**,
   about **12 cm above the gear bottom** and **10 cm ahead** of the centre. Boards held with VHB tape/glue until the hole spacing is measured (or M2 screws + 8 standoffs).
5. Left board → HAT port A, right board → port B (≈ 30 cm 22-pin ribbons). Baseline 60 mm between lens centres.
6. **Focus** both M12 lenses at **~30 cm** on a printed target, then lock (thread-lock dot or tape) and mark the position.
7. **IR dot projector (850 nm)** between the two cameras, aimed at the same spot as the cameras. Power from the UBEC splice (check its rating).
8. Pi GPIO14/15/GND → Pixhawk TELEM2 (`docs/wiring.md`).

## 6. Before the first power-up
- [ ] No shorts on the PDB (multimeter).
- [ ] Props **off**.
- [ ] Every connector seated, ribbons latched.
- [ ] Battery strapped about **20 mm behind centre** (its front end must clear the camera wedge's rear tab); check the CG by lifting at the centre: level.
- [ ] **Measure the lens-centre height above the gear bottom** (likely ≈ 106 mm with the wedge under the bottom plate, not the 120 mm design value) and the offset ahead of centre; put both in `config/drone.yaml` before calibrating.

## 7. Software bring-up order
1. QGC: flash ArduCopter 4.7.3 (`fmuv3`, or `Pixhawk1-1M` on a 1 MB board) → frame *Quad X* → sensor calibration (accel, compass, level) → radio calibration → `ardupilot/params_pushpak.parm` → reboot → load it again → reboot.
2. ESC calibration, motor test (spin directions; swap two wires to fix).
3. Pi: `rpicam-still` (both views), `python -m pytest`, stereo calibration (B2), then `sudo systemctl enable --now pushpak.service`.
4. Props on only for the tethered hover test (`docs/test_plan.md` T3).
