# Checklists

Print these. Tick every line, every flight. **Two people** for every powered test: pilot (RC, kill switch) and operator (laptop/Pi, logs, tether).

**The propellers stay on the motors.** Bench work (setup, calibration, Pi tests, hand carry) is done with the **flight battery unplugged**
(Pixhawk on USB, Pi on a USB-C supply or power bank). Anything that can spin a motor (arming, motor test, ESC calibration) is a
**live flight**: drone held down or tethered, everyone clear, kill switch in hand.

## A. LiPo handling (2× 3S 3300 mAh 25C)
- [ ] Charge only in the **LiPo-safe bag**, on a non-flammable surface, attended, balance mode, **1 C (3.3 A)**.
- [ ] Storage voltage 3.80–3.85 V/cell if not flying within 2 days.
- [ ] Before flight: 12.4–12.6 V (4.15–4.2 V/cell), cells within 0.03 V of each other.
- [ ] Land at 3.6 V/cell under load (ArduCopter lands by itself at 10.5 V = 3.5 V/cell, `BATT_FS_LOW_ACT`).
- [ ] Puffy, dented, or hot battery: **do not use**. Put it in the bag outside.
- [ ] Never leave a battery connected to the drone when not testing.

## B. Pre-flight (every flight)
**Frame and props**
- [ ] Props: correct direction per motor (M1 FR CCW, M2 RL CCW, M3 FL CW, M4 RR CW), no chips, nuts tight.
- [ ] Arms tight, landing gear tight, skids not cracked.
- [ ] Nothing can touch a prop: CSI ribbons, tether, zip-tie tails.
- [ ] Battery strapped, cannot slide.

**Camera and markers**
- [ ] Lens clean, focus still locked at ~30 cm (paint/tape mark not moved).
- [ ] Camera mount at 45°, portrait, board firmly held.
- [ ] Every marker flat and glued down (no lifted corner), none missing; lighting even.
- [ ] `config/markers_course.yaml` matches the course as laid out today (tape-measured X/Y).

**Electronics**
- [ ] UBEC output 5.0–5.2 V (first time and after any crash).
- [ ] Pi boots; `systemctl status pushpak` active; clearance shown in the log/console.
- [ ] QGC: no PreArm messages, EKF OK, **DISTANCE_SENSOR** and **VISION_POSITION_ESTIMATE** from the Pi arriving at ≥ 10 Hz (MAVLink Inspector), local position shown.
- [ ] Mode switch (SwC) in **Stabilize** or **Loiter**, **not Guided**, before arming.
- [ ] Kill switch (SwA) tested: arm on the ground, flip kill, motors stop.
- [ ] `config/modes.yaml` mode matches the test plan step (20cm / 15cm / 10cm).

**Area and safety**
- [ ] **Tether** attached to the frame centre, other end held/anchored, length < 1.5 m.
- [ ] People ≥ 2 m away, eye protection for anyone close.
- [ ] Phone on tripod recording the side view against the tape measure (ground truth).
- [ ] Drone on the start mark, **nose pointing along the course** (the mission flies along the heading it has when armed), first markers in the camera view.
- [ ] Fire extinguisher / sand bucket + LiPo bag within reach.

## C. Arming and the mission
1. [ ] Operator: "logs running" (ArduCopter logs from boot, `LOG_DISARMED 1`; the Pi writes `~/pushpak_logs/`).
2. [ ] Pilot: arm in Stabilize/Loiter, throttle low.
3. [ ] Pilot: flip SwC to **Guided** within a few seconds (ArduCopter disarms after `DISARM_DELAY` 10 s on the ground) → the Pi sends the take-off and the mission starts (TAKEOFF → CLIMB → FOLLOW).
4. [ ] Pilot keeps a hand on SwC. **In Guided the sticks do nothing: flipping SwC to Loiter (hover) or Stabilize takes control back**, and the Pi mission stops.
5. [ ] At the course end the mission lands (LAND mode) and ArduCopter disarms by itself.
6. **Abort:** SwC → Loiter (hover) or Stabilize; **kill (SwA)** if anything is touching or burning.

## D. Post-flight
- [ ] Disarm, **unplug the battery first**, then everything else.
- [ ] Motor temperature: touch test, ≤ warm. Hot = check props/ESC calibration.
- [ ] Copy logs: `scp pi@<ip>:~/pushpak_logs/*.csv logs/`, the `.bin` DataFlash log from the SD card or QGC (*Analyze Tools → Log Download*).
- [ ] Run `python -m tools.analyze_logs logs/<file>.csv --bin <file>.bin` and note RMSE / min clearance in the test sheet.
- [ ] Note anything odd (vibration, drift, lost markers) in the test sheet.

## E. Tether
- Use braided fishing line or paracord, **≤ 1.5 m**, tied to the frame centre (not an arm), anchored to a heavy object.
- Keep it slack in normal flight; it should only stop a fly-away or a climb into the ceiling.
- Check the knot and the line for prop nicks before every flight.
