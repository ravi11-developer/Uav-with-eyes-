# Fixing the take-off slide: step-by-step in QGroundControl

**Problem:** in Stabilize, raising the throttle slowly makes the drone slide the same way across the floor, and it never lifts off.

> **UPDATE 2026-11-30: the board and its logs were checked; see [Diagnosis_Result.md](Diagnosis_Result.md).** The main cause is
> **slow, insufficient throttle (max 19–24 % output; hover needs ≥ 35 %) causing Stabilize controller wind-up on the ground**.
> The level offset is only ~1° (a minor factor). Also: on the board **the SwA kill switch is NOT set up (`RC5_OPTION` = 0)**,
> `LOG_DISARMED` = 0 and `BATT_MONITOR` = 0, so fix those first (Diagnosis_Result.md, "Fix" step 1) before relying on Step 4 below.

> **Safety (props are on the motors):** do Steps 0–3 with the Pixhawk powered **from USB only and the flight battery unplugged**.
> Without the battery the ESCs have no power, so the motors cannot spin even if something arms by mistake.
> Plug the battery in only at Step 4.

---

## Step 0: QGroundControl basics (read once)

| What | Where in QGC |
|---|---|
| **Connect** | Plug the Pixhawk's micro-USB into the laptop and open QGC. It connects by itself; the top toolbar fills with icons and the vehicle status. |
| **Vehicle Setup** (all the setup pages) | Click the **"Q" icon at the top-left** → in the *Select Tool* popup choose **Vehicle Setup / Vehicle Configuration**. (Older QGC versions: the **gear icon** in the top toolbar.) The pages are listed in the left sidebar: *Sensors, Radio, Flight Modes, Motors, Safety, Parameters…* A page with a **red** icon still needs setting up, so **don't fly while anything is red.** |
| **Fly View** (map + attitude display) | "Q" icon → **Fly** (or the paper-plane icon in older versions). |
| **Analyze Tools** (logs, MAVLink Inspector) | "Q" icon → **Analyze Tools**. |
| **Parameters** | Vehicle Setup → **Parameters** (bottom of the sidebar). Type a name in the **Search** box, **click the row**, change the value in the side panel, then click **Save**. The value is sent to the Pixhawk at once. If the toolbar shows a "reboot required" notice, use **Tools** (top-right) → **Reboot Vehicle**. |
| **Messages** | Status and error text from the Pixhawk (e.g. "PreArm: …", "Trim saved") appear in the messages indicator in the top toolbar. Click it to read them. |

---

## Step 1: Confirm the cause (about 5 min, USB only)

### 1a. Find a truly flat reference
1. Put the drone on its landing gear on the floor or a table.
2. Put a spirit level, or a phone with a level app (iPhone *Measure → Level*; on Android any "bubble level" app), on the **frame's centre plate**,
   not on the Pixhawk. Measure in both directions (front-back and left-right).
3. Shim under the skids with paper or cardboard until the **frame** reads 0°. From now on this is your "level surface".
   (If the motors visibly sit at different heights, see Step 3.)

### 1b. Read the Pixhawk's roll and pitch
**Option A: Fly View numbers (easiest)**
1. Open the Fly View. Find the **telemetry values panel** (the box of numbers, usually at the bottom or right of the screen).
2. Click the **pencil/edit icon** on that panel (desktop: you can also **right-click** the panel).
3. Click **+** to add a cell, then click the new cell to open its *Value Display* editor.
   In the **top-left list** choose **Vehicle**; in the **top-right list** choose **Roll**. Add another cell for **Pitch** the same way.
4. Click the **lock icon** to save the layout.
5. Read Roll and Pitch with the drone standing on the level surface and nobody touching it.

**Option B: MAVLink Inspector (exact values)**
1. "Q" icon → **Analyze Tools** → **MAVLink Inspector** in the left sidebar.
2. Click **ATTITUDE** in the message list. `roll` and `pitch` are in **radians**: multiply by **57.3** to get degrees
   (0.035 rad ≈ 2°, 0.05 rad ≈ 3°).

**Result:**
- Roll or pitch more than **~1–2°** with the frame level → **cause confirmed**. Go to Step 2.
- Both within ~1° → the calibration is not the main cause. Do Step 3 (mechanical) and Step 6 (log), and send me the results.

### 1c. Check the board orientation (the arrow)
1. Look at the Pixhawk: the **white arrow** must point to the **front of the drone** (between motor 1 front-right and motor 3 front-left).
2. In QGC: Vehicle Setup → **Parameters** → search **`AHRS_ORIENTATION`**. It must be **0 (None)** when the arrow points forward.
   (The same setting is under Vehicle Setup → **Sensors** → **Sensor Settings** → **AutoPilot Orientation** = `ROTATION_NONE`/None.)
3. Hand test with the attitude indicator (artificial horizon) in the Fly View:
   - Lift the **nose up** → Pitch value goes **positive**, and the horizon line moves **down** (like looking out of a climbing plane).
   - Lower the **right side** → Roll goes **positive**, and the horizon tilts the other way.
   - If either axis reacts the wrong way or on the wrong axis, the orientation is wrong. **Fix it before calibrating**,
     because ArduPilot says orientation must be set *before* accelerometer calibration.

---

## Step 2: Fix the level (about 10 min, USB only)

### 2a. Redo the accelerometer calibration with the Pixhawk mounted on the frame
1. Vehicle Setup → **Sensors** → click **Accelerometer**.
2. A dialog asks for the **Autopilot Orientation**: leave it at **None / ROTATION_NONE** (arrow forward). Click **OK**.
3. The centre of the screen shows which position to hold the drone in. For each one: **hold the whole drone still** in that position,
   then click **Next**. ArduPilot usually asks for this order (follow the on-screen text if it differs):
   1. **Level**: standing on its gear on your level surface.
   2. **On its LEFT side**: left arm/props pointing down.
   3. **On its RIGHT side**.
   4. **Nose DOWN**: front pointing at the floor.
   5. **Nose UP**.
   6. **On its BACK** (upside down).
   - **Props are on:** hold the drone in the air for the side, nose and back positions, or rest it on a table edge so no propeller
     takes the weight. The Pi/cameras on top must not carry the weight when it is upside down.
   - Being **still** matters much more than the angle being exact (ArduPilot docs). Wait 2–3 s after placing it before clicking Next.
4. Wait for **"Calibration successful"**. If it fails, repeat and keep the drone stiller.

### 2b. Level Horizon (the key step for your problem)
1. Put the drone back on the **level surface from 1a**, standing on its gear, and don't touch it.
2. Vehicle Setup → **Sensors** → click **Level Horizon**. Leave the orientation at None → click **OK**.
3. Wait for it to finish (a few seconds).

### 2c. Reboot and re-check
1. Vehicle Setup → **Parameters** → **Tools** (top-right) → **Reboot Vehicle**. Wait for QGC to reconnect.
2. Repeat **Step 1b**: Roll and Pitch should now read **0 ± 1°** on the level surface.
3. Parameters → search **`AHRS_TRIM`**. Note the values of **`AHRS_TRIM_X`** (roll) and **`AHRS_TRIM_Y`** (pitch), in radians.
   This is how far the board sits tilted on the frame. More than about **0.05 rad (~3°)** means the mount is noticeably tilted:
   do Step 3a, then repeat Step 2b. ArduPilot can only correct up to about 10°.

---

## Step 3: Mechanical checks (about 10 min, battery unplugged)

### 3a. Flight controller mount
- Look at the drone from the **side** and from the **front** at eye level: the Pixhawk's top should be parallel to the frame plates.
- Foam tape or damping balls squashed more on one side tilt the board. Re-seat it so it sits flat, then redo **Step 2b**.

### 3b. Motors
- Look along each arm from the front and the side: every motor should sit **straight up**, not twisted or leaning.
  A twisted arm or a loose motor tilts that motor's thrust.
- Wiggle each motor and arm: nothing should move. Tighten loose screws (blue Loctite, per the assembly guide).

### 3c. Centre of gravity (balance)
- With the battery strapped in its flight position, lift the drone with two fingers under the **centre** (under the Pixhawk),
  first under the front-back line, then the left-right line.
- It should hang **level**. If one side drops, move the battery (or other parts) toward the opposite side until it balances.

### 3d. Transmitter trims (FS-i6X)
- The FS-i6X has **4 trim switches**, one beside each stick. The home screen shows a small marker for each trim.
  Every marker must be at the **centre**. Push each trim toward the centre: the TX gives a **different (longer) beep at the centre**.
- On the TX: **Menu → Functions setup → Subtrim**. All channels should be **0**.
- In QGC: Vehicle Setup → **Radio**. Let the sticks go to centre and watch the **Channel Monitor**: channel 1 (roll) and channel 2 (pitch)
  should be around **1500**. Then check the parameters **`RC1_TRIM`** and **`RC2_TRIM`**: they should match those centre values
  (within ~10). If they don't, run the radio calibration again with the trims centred (Radio page → **Calibrate** → **OK**,
  move the sticks as shown and click **Next** for each position; move every switch through its full range when asked; click **Next** to save).

---

## Step 4: Take-off technique (props on, battery in, tethered)

This is the first powered step. Use the tether from `docs/checklists.md` (≤ 1.5 m line tied to the **frame centre**, anchored to something heavy).
Two people: a **pilot** (sticks + kill switch) and an **operator** (laptop, watches messages).

1. **Before plugging the battery:** mode switch **SwC = Stabilize**. Kill switch **SwA in the RUN position** (flip it once on the ground to check it
   shows the motor-stop message in QGC, then back). Everyone stands clear of the props.
2. **Floor:** use a **non-slip surface** (rubber mat, carpet, or tape the skids). Your rounded 3D-printed skids slide easily on smooth tiles.
3. Plug in the battery (full charge: a 3S pack reads about 12.4–12.6 V). Check QGC: no red messages, no "PreArm:" errors.
4. If your Pixhawk has the **safety switch** (red button), press and hold it until the LED is **solid red**.
5. **Arm:** throttle fully down and **yaw (left stick) fully right**, hold until the motors start idling (a few seconds). Release the yaw.
6. **Take off decisively:**
   - Move the throttle **smoothly but quickly** from idle to about **55–60%** in about **1 second**. Don't creep it up.
   - As soon as the drone leaves the ground, **ease back to about 45–50%** (your hover point is near `MOT_THST_HOVER 0.45`) and climb to **0.5–1 m**.
   - If it moves sideways, push the **right stick the opposite way**. In Stabilize the drone does **not** hold position by itself; you do that with the right stick.
7. **Abort:** if it tips, hits something, or the tether goes tight: **throttle to zero and flip SwA (kill)**.
8. **Land and disarm:** lower the throttle slowly to touch down, then throttle fully down + **yaw fully left** until the motors stop.
   (ArduCopter also disarms by itself 10 s after landing, `DISARM_DELAY 10`.)
9. Unplug the battery first after every flight.

---

## Step 5 (optional): Trim out a small leftover drift in the air (Save Trim)

Do this only if, after Steps 2–4, the drone **flies** but still drifts gently one way in Stabilize.
It needs a **spare 2-position switch**: SwA (kill, ch5) and SwC (modes, ch6) are already used, so use **SwB or SwD on channel 7**.

1. **TX:** Menu → **Functions setup → Aux. channels** → set **Channel 7 = SwB** (or SwD).
2. **QGC:** Vehicle Setup → **Radio** → watch the Channel Monitor: flipping that switch must move **channel 7 above 1800** (high) and below 1200 (low).
   If channel 7 doesn't move, the receiver isn't sending 7 channels. Stop here and tell me; don't guess.
3. **QGC:** Parameters → search **`RC7_OPTION`** → set it to **5 (Save Trim)** → **Save**.
4. Switch **low**. Fly in **Stabilize**, and use the **TX trim switches** (roll/pitch) until the drone hovers without drifting.
5. Land, **throttle fully down**, let go of the roll/pitch stick, and flip the ch7 switch **high for at least 1 second**.
   QGC's messages should show **"Trim saved"**.
6. Flip the switch **low** again, **re-centre the TX roll/pitch trims** (Step 3d), and fly again. It should now hover level. Repeat if needed.

(Alternative: **AHRS AutoTrim**, `RC7_OPTION` = **182**. Hover, flip ch7 high, hold position with the sticks for about 25 s, flip it low to save, and land.
See the ArduPilot AutoTrim page.)

---

## Step 6: Download the log (so I can check the cause with data)

`LOG_DISARMED 1` is set, so the Pixhawk records every power-up, including the failed take-offs.
1. Connect over **USB** (much faster than a radio link).
2. "Q" icon → **Analyze Tools** → **Log Download** → click **Refresh**.
3. Without GPS the dates may show as 1970, so use the **highest log number** (the newest). Pick the one from the failed take-off
   (or the largest of the most recent few). Tick it → click **Download** → choose a folder.
4. Send me the `.bin` file. The repo tool can read it: `python tools/analyze_logs.py --bin <file>.bin`.
   The log shows the board attitude (ATT), stick inputs (RCIN) and the four motor outputs (RCOU), which tells us whether the tilt was the cause.

---

## References (official docs)
- ArduPilot: Accelerometer Calibration (level position is what the controller treats as level): https://ardupilot.org/copter/docs/common-accelerometer-calibration.html#calibration-steps
- ArduPilot: Mounting the Flight Controller (arrow forward, `AHRS_ORIENTATION` before accel cal): https://ardupilot.org/copter/docs/common-mounting-the-flight-controller.html
- ArduPilot: When Problems Arise ("copter always tends to fly in one direction"): https://ardupilot.org/copter/docs/common-when-problems-arise.html#copter-common-problems
- ArduPilot: AutoTrim / Save Trim (procedures, mount/CG/motor-tilt causes): https://ardupilot.org/copter/docs/autotrim.html
- ArduPilot: Auxiliary functions (`RCx_OPTION` 5 = Save Trim, 182 = AHRS AutoTrim, triggers above 1800 µs): https://ardupilot.org/copter/docs/common-auxiliary-functions.html
- ArduPilot: Takeoff Throttle Ramp (sitting at part thrust on the ground can tip the vehicle): https://ardupilot.org/copter/docs/takeoff-throttle-ramp.html
- ArduPilot: Radio Control Calibration: https://ardupilot.org/copter/docs/common-radio-control-calibration.html
- QGC: Sensors for ArduPilot (Accelerometer, Level Horizon, Sensor Settings): https://docs.qgroundcontrol.com/master/en/qgc-user-guide/setup_view/sensors_ardupilot.html
- QGC: Vehicle Setup overview: https://docs.qgroundcontrol.com/master/en/qgc-user-guide/setup_view/setup_view.html
- QGC: Parameters (search, edit, Tools menu): https://docs.qgroundcontrol.com/master/en/qgc-user-guide/setup_view/parameters.html
- QGC: Instrument panel (adding Roll/Pitch values): https://docs.qgroundcontrol.com/master/en/qgc-user-guide/fly_view/instrument_panel.html
- QGC: MAVLink Inspector: https://docs.qgroundcontrol.com/master/en/qgc-user-guide/analyze_view/mavlink_inspector.html
- QGC: Radio setup: https://docs.qgroundcontrol.com/master/en/qgc-user-guide/setup_view/radio.html
- QGC: Log Download: https://docs.qgroundcontrol.com/master/en/qgc-user-guide/analyze_view/log_download.html
