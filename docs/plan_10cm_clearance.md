# Build Plan: 10 cm Constant Clearance (budget ≤ ₹10,000)

Revised goal: fly the cardboard course autonomously at a **constant 10 cm clearance**, with vision as the main clearance measurement. Speed and size don't matter. An IR projector is now allowed.

## 1. Assumptions (confirm these first)

1. **The lab provides the drone platform.** That means the 450 frame, Pixhawk 2.4.8, motors, ESCs, props, battery, charger and RC transmitter. ₹10k cannot buy a whole drone *and* the sensors.
2. **The lab provides a Raspberry Pi 5 or a Jetson Nano.** The IMX219-83 needs **two** camera ports, and the Pi 4 has only one. If the lab can't provide one, a Pi 5 4GB costs about ₹5.5–6.5k and the budget breaks; see Section 4.
3. **The downward ToF/LiDAR/ultrasonic ban still applies for control.** Those sensors are used only for logging, as ground truth.

## 2. The key idea: clearance is not the camera's range

Clearance is measured from the **bottom of the landing gear**. The camera sits on the frame, about **12 cm above** that point (measure your landing gear). It is tilted **60° down**.

At 10 cm clearance:

| Quantity | Value |
|---|---|
| Camera height above ground | 10 + 12 = **22 cm** |
| Distance to ground along the camera's centre ray (60°) | 22 / sin 60° = **25 cm** |
| View covers (IMX219-83, about 56° vertical FOV at 4:3) | rays from 32° to 88° below horizontal |
| Ground visible | from almost directly below up to **~35 cm ahead** of the camera |

Stereo numbers at **320×240** (f ≈ 226 px, baseline B = 60 mm):

| Ray | Distance | Disparity d = f·B/Z |
|---|---|---|
| Near edge (88°) | 22 cm | 62 px |
| Centre (60°) | 25 cm | 54 px |
| Far edge (32°) | 41 cm | 33 px |

- Use SGBM with **`numDisparities = 96`**. The closest it can measure is Z_min = f·B/96 = 226 × 0.06 / 96 ≈ **14 cm**, which leaves margin below the 22 cm near ray. With 64 disparities, Z_min ≈ 21 cm, which would sit right at the edge at 10 cm clearance.
- Depth step per pixel at 25 cm: Z² / (f·B) = 0.0645 / 13.6 ≈ **4.7 mm**. With sub-pixel matching and plane fitting, the result is about **1–2 mm**.
- At 640×480 the error halves, but the frame rate drops. Start at 320×240 and aim for ≥ 10 Hz.

**Conclusion:** 10 cm clearance is well inside the camera's working range. No special close-range sensor is needed.

The f value here is an estimate from the lens's 83° diagonal field of view. The checkerboard calibration in week 2 gives the true value.

**Ground effect:** the props sit about 30 cm above the ground (12 cm gear + ~8 cm frame + 10 cm clearance). The thrust boost is about 1%, which is negligible.

## 3. System architecture

```
IMX219-83 stereo (mounted high, 60° down)
        │ 2× CSI
        ▼
Raspberry Pi 5 / Jetson Nano (lab)
  grayscale + rectify → SGBM → 3D points → level with autopilot roll/pitch
  → RANSAC planes → clearance under footprint + step ahead
  → Kalman filter → stop-climb-go logic → pymavlink / MAVSDK
        │ MAVLink UART (TELEM2)
        ▼
Pixhawk 2.4.8 · ArduPilot (recommended; see §8) or PX4
  EKF (IMU + baro + optical flow once fitted)
        │
        ▼
ESCs + motors        RC transmitter = manual override / kill switch
```

**What changed from the old plan:**

| Old (0.4 m clearance) | New (10 cm) | Why |
|---|---|---|
| Fly at a constant 0.3–0.5 m/s and climb using look-ahead | **Stop-climb-go:** step seen → stop → climb → continue at 0.1–0.2 m/s | Speed no longer matters, and at 10 cm a 20 cm box would hit the landing gear if the climb were late |
| Plain cardboard texture as the top risk | **Optional cheap dot projector** (low-power laser or LED dot/grid module) | IR/active projection is now allowed. It adds texture, the same trick the RealSense uses. Add it only if plain cardboard fails in week 2. |
| Clearance target 0.4–0.5 m | **10 cm** | New requirement |

**Stop-climb-go logic:**

1. **FOLLOW:** move forward at 0.15 m/s and hold 10 cm above the highest plane under the footprint.
2. **Step up seen ahead** (the plane ahead is > 3 cm higher): stop forward motion. Climb to (new plane height + 10 cm), then continue.
3. **Step down:** keep the height until the whole footprint is past the edge (the "highest plane under footprint" rule), then descend to 10 cm.
4. **Slope:** no stop needed. Follow the tilted plane at 10 cm vertical clearance.

Warning distance: the camera sees about 35 cm ahead, and the gear reaches the edge after about 25–30 cm. At 0.15 m/s that gives about **2 s** to stop and climb. A 20 cm climb at 0.2 m/s takes 1 s.

## 4. Bill of materials (₹10,000 cap)

| Item | Purpose | Price (India) | Must have? |
|---|---|---|---|
| Waveshare IMX219-83 stereo camera | Main clearance sensor (vision) | ₹4,250 (Rees52) – ₹4,800 (Robu, incl. GST) | Yes |
| MicoAir MTF-01 optical flow | Indoor velocity and position hold for the autopilot EKF. Matek 3901-L0X (~₹3,085, InsideFPV) is a cheaper ArduPilot-only alternative. Its ToF is logged only, never used for control. | ~₹4,200 (Probots; currently out of stock), or ~$23 + shipping from the MicoAir store | Yes |
| 5 V 5 A regulator (BEC) for the Pi | Clean power for the Pi 5 | ~₹500 (estimate) | Yes |
| Longer 22-pin CSI cables + 3D-printed 60° mount | Mount the camera high and tilted | ~₹400 (estimate) | Yes |
| Sharp GP2Y0A41SK0F (4–30 cm IR triangulation) | Second ground-truth check, only if the TA allows it. Never for control. | ₹372 (Rees52, preorder) – ₹650 (IndiaMART) | Optional |
| Dot/grid projector module | Texture on plain cardboard | ~₹200–400 (estimate) | Optional, only if needed |
| **Total (must-haves)** | | **≈ ₹9,350 – 9,900** | |

**If the lab has no Pi 5 or Jetson:** a Pi 5 4GB (~₹5.5–6.5k) pushes the total to about ₹15–16k. The only way back under ₹10k is to drop the MTF-01 and estimate velocity from the stereo frames (visual odometry). That's possible, but it's the riskiest part of the project. Avoid it if you can borrow a board.

**Don't buy:** a RealSense D435 (~₹25–35k, and it only reaches ~10 cm at its lowest resolution), or a Sharp GP2Y0A21 (10–80 cm, ambiguous below 10 cm).

## 5. Targets (deliverables locked after the presentation, so under-promise)

| Metric | Target |
|---|---|
| Clearance setpoint | 10 cm |
| Clearance RMSE, flat sections | ≤ 2 cm |
| Clearance RMSE, slopes (≤ 30°) | ≤ 2.5 cm |
| Minimum clearance during any run | ≥ 5 cm, with no contact |
| Steps handled | Up to 20 cm, using stop-climb-go |
| Forward speed | 0.1–0.2 m/s |
| Perception rate | ≥ 10 Hz |
| Ground truth | MTF-01 ToF (logged) + tape-measured box heights (+ Sharp, if allowed) |

## 6. Timeline (5 weeks)

| Week | Work | Done when |
|---|---|---|
| **1** | Confirm lab inventory and the ToF rule. Order the camera and MTF-01. Set up the Pi (OpenCV, picamera2, pymavlink) and ArduPilot SITL on laptops. | Parts ordered, SITL runs |
| **2** | Stereo calibration (checkerboard). **Bench test:** camera on a stick held 22 cm above the floor (= 10 cm clearance) over the floor, a box and a ramp. Compare with a tape measure. Test plain cardboard; add the projector if matching fails. | Clearance error ≤ 5 mm on the bench |
| **3** | Mount everything on the drone. Manual flights with logging. Enable MTF-01 flow for position hold. **Offboard hover, stepping down in height** 30 → 20 → 15 → 10 cm over a flat floor, tethered, with a safety pilot. | Stable 10 cm hover over the floor |
| **4** | Single box with stop-climb-go, step down, then a ramp. Tune the PID. | Clears a 20 cm box with no contact |
| **5** | Full course, N repeated runs. Compute RMSE per terrain type against ground truth. Write the report and record the demo. | Metrics table + logs |

## 7. Risks specific to 10 cm

| Risk | Mitigation |
|---|---|
| A step taller than 10 cm hits the gear | Stop-climb-go; the camera sees ~35 cm ahead; slow speed |
| Plain cardboard gives too few stereo matches | Box edges and corners + RANSAC; dot projector as backup |
| Barometer jumps from prop wash near the ground | Clearance comes from vision, not the barometer; the barometer is only the EKF's height reference |
| Height wobble of ±2–3 cm is a big fraction of 10 cm | Kalman filter, a tuned vertical PID, and the ≥ 5 cm minimum-clearance failsafe (climb if below) |
| Pi 5 too slow | 320×240, crop to the region of interest, numDisparities = 96 (don't go lower, or the near range is lost) |
| Lab has no Pi 5/Jetson | Borrow one (it decides the budget). Last resort: visual odometry instead of the MTF-01 |

## 8. One-week hardware MVP (fast path)

**Scope:** vision holds a constant 10 cm. A pilot (or later the Pi) moves the drone slowly forward. Full autonomy comes after the MVP.

**Shortcut:** the Pi doesn't run its own height controller. It computes the clearance from stereo and sends it to the Pixhawk as a **MAVLink `DISTANCE_SENSOR`** message. ArduPilot's built-in **surface tracking** (in ALT_HOLD/LOITER) then holds that distance above the terrain. To climb before a box, the Pi reports the clearance to the **highest surface under the drone or within the look-ahead window**, so the autopilot starts climbing early.

ArduPilot settings (check the parameter names for your firmware version):
- `RNGFND1_TYPE = 10` (MAVLink)
- `RNGFND1_ORIENT = 25` (down)
- `RNGFND1_MIN` / `RNGFND1_MAX` (about 5 cm / 60 cm)
- `SURFTRAK_MODE = 1` (follow ground)

**Firmware:** use ArduPilot. It runs on Pixhawk 2.4.8 clones, and surface tracking plus MAVLink rangefinders work out of the box.

| Day | Task |
|---|---|
| 0 | Order the camera from the fastest in-stock seller, plus the BEC and cables. Order flow in parallel; it's optional for the MVP. Get the drone + Pi from the lab. Print the mount. |
| 1–2 | Drone flies manually in Stabilize/AltHold on ArduPilot. Pi: OS, OpenCV, picamera2 (two cameras), pymavlink. Write stereo → RANSAC → clearance. |
| 3 | Camera arrives. Checkerboard calibration. Bench test at 22 cm camera height against a tape measure. |
| 4 | Mount the camera and Pi. Connect Pi → Pixhawk UART and send DISTANCE_SENSOR. Hand-carry the drone with **props off** and check the reading in Mission Planner/QGC. |
| 5 | Tethered flights in ALT_HOLD with surface tracking: 30 → 20 → 10 cm over a flat floor. |
| 6 | One box and one ramp. Add the look-ahead trick. Tune the surface-tracking time constant. |
| 7 | Buffer. Record video and logs. Compute the error against tape-measured heights. |

**Upgrade after the MVP:** add optical flow (LOITER position hold). The Pi then sends a slow forward velocity in GUIDED mode, for full autonomy.

## 9. Open questions for the TA/lab
1. Is the 450 drone platform (frame, Pixhawk, motors, battery, RC) provided?
2. Is a Raspberry Pi 5 or Jetson Nano available to borrow?
3. Does the downward ToF/LiDAR ban still hold now that IR projection is allowed?
4. May a Sharp IR triangulation sensor be used as ground truth?
