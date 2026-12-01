# Assembly guide (text version)

Current hardware (2026-12-01): Raspberry Pi 4 Model B, **one OV9281** camera reading ArUco markers, no optical flow, no IR projector,
optional TF-Luna (logged only). See `Debug/Indoor_Autonomy_ArUco.md` §6.1. The visual HTML guide (`docs/assembly/`) still
shows the earlier stereo build (Pi 5 + CamArray HAT); follow this text where they differ.
**The props stay on the motors: do every bench step with the flight battery unplugged** (`docs/checklists.md`).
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
5. *(Optional)* TF-Luna under the frame, lens facing down, unobstructed. Cable to the **Pi 4 UART3** (pins 7/29, `docs/wiring.md` §6), never to the Pixhawk.

## 4. Power for the Pi
1. UBEC 5 V 5 A: input from the PDB lead, output to the Pi header (**pins 2 + 4 = 5 V, pins 6 + 9 = GND**). **Measure 5.0–5.2 V before connecting the Pi.** Splice the TF-Luna's 5 V/GND onto the UBEC output (if fitted).
2. Route the UBEC away from the Pixhawk (magnetic and electrical noise).

## 5. Raspberry Pi 4 + one OV9281
1. Fit the cooler/fan to the Pi 4. Flash the microSD (Raspberry Pi OS Bookworm 64-bit), run `pi/setup_pi.sh`.
2. Mount the Pi on the top plate (standoffs or foam tape).
3. **First check, before mounting the camera:** one OV9281 board of the B0266 kit → Pi 4 CSI connector with the kit's
   **15-pin ↔ 22-pin** cable (no CamArray HAT). `rpicam-still --list-cameras` must list the ov9281.
4. Camera mount: a **3D-printed 45° wedge with the board turned 90° (portrait)** at the front, so the camera looks
   **45° below horizontal** with its wide 75° side along the course, about **12 cm above the gear bottom** and **10 cm ahead** of the centre
   (`Debug/Indoor_Autonomy_ArUco.md` §4). Rigid: vibration blurs the markers. Check in the first image that no leg or prop guard is in view.
5. **Focus** the M12 lens at **~30 cm** on a printed marker, then lock it (thread-lock dot or tape) and mark the position.
6. Pi GPIO14/15/GND → Pixhawk TELEM2 (`docs/wiring.md`).

## 6. Before the first power-up
- [ ] No shorts on the PDB (multimeter).
- [ ] Flight battery **unplugged** (props stay on; nothing must be able to spin).
- [ ] Every connector seated, ribbons latched.
- [ ] Battery strapped so the CG is at the centre (it must clear the camera wedge); check by lifting at the centre: level.
- [ ] **Measure the lens-centre height above the gear bottom** (likely ≈ 106 mm with the wedge under the bottom plate, not the 120 mm design value) and the offset ahead of centre; put both in `config/drone.yaml` (`mono_camera`) before calibrating.

## 7. Software bring-up order
1. QGC: flash ArduCopter 4.7.3 (`fmuv3`, or `Pixhawk1-1M` on a 1 MB board) → frame *Quad X* → sensor calibration (accel, compass, level) → radio calibration → `ardupilot/params_pushpak.parm` → reboot → load it again → reboot.
2. ESC calibration, motor test (spin directions; swap two wires to fix). **Props are on: these spin the motors, so treat them as a live flight** (drone held down or tethered, everyone clear, kill switch in hand).
3. Pi: `rpicam-still` (one view), `python -m pytest`, ChArUco camera calibration (`Debug/Indoor_Autonomy_ArUco.md` §5.2, §7 step 3), then `sudo systemctl enable --now pushpak.service`.
4. Battery in only for the tethered hover test (`docs/test_plan.md` T3).
