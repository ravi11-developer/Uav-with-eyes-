# Diagnosis: why the drone slides and won't take off (from the board itself, 2026-11-30)

Data read over USB from the Pixhawk (read-only, nothing was changed on the board):
all 990 parameters, live attitude, and the 8 DataFlash logs on the SD card.
Everything is saved in [board_dump_2026-11-30/](board_dump_2026-11-30/) so you can check it yourself
(`fc_params.parm`, `fc_info.json`, `logs/log_1..8.bin`, and `ana.py`, the script that made the tables below).

Board: **ArduCopter 4.7.3, fmuv3 (stock ArduPilot, not a Radiolink build), frame QUAD/X, one IMU, internal IST8310 compass.**
Logs 2, 3, 4 and 6 are only motor tests. **Logs 1, 5, 7 and 8 are the take-off attempts.**

---

## Root cause (what the logs show)

**The throttle was raised too slowly and never reached lift-off thrust. While the drone sat on its skids at part throttle,
Stabilize mode's roll/pitch/yaw integrators wound up and drove the motors very unevenly, which tipped and pushed the drone sideways.**

### 1. Not enough throttle: it could never lift off
| Log | Max throttle stick (RCIN C3) | Max stick travel | Max throttle out (CTUN.ThO) |
|---|---|---|---|
| 1 | 1299 µs | 31 % | **0.19** |
| 5 | 1306 µs | 32 % | **0.20** |
| 7 | 1346 µs | 36 % | **0.24** |
| 8 | 1329 µs | 34 % | **0.21** |

In Stabilize, **mid-stick (~1480 µs with your calibration RC3_MIN 1000 / RC3_MAX 1961) gives `MOT_THST_HOVER`**, which is
**0.35** on your board (default, never learned, because the drone has never hovered). A 1.4 kg drone probably needs more than that.
In every attempt the output stayed at **0.19–0.24**, well below the thrust needed to lift the drone.

### 2. Sitting on the ground at part throttle winds up the controller
ArduCopter 4.7.3 source, `ArduCopter/mode_stabilize.cpp`: the rate-controller I-terms are reset **only while the throttle is at zero**
(`GROUND_IDLE` → `reset_rate_controller_I_terms_smoothly()`). As soon as the throttle is above zero (`THROTTLE_UNLIMITED`) the
"landed" flag is cleared and the full controller runs, **even though the skids are still on the floor**.
(AltHold is different: in `Landed_Pre_Takeoff` it keeps resetting the I-terms until it actually takes off; see `mode_althold.cpp`.)

On the floor the drone cannot rotate, so any small attitude error never goes away and the integrator keeps growing.
**Log 5 shows exactly this** (the full table is printed by `ana.py logs/log_5.bin 0.5`):

| Time after arming | Throttle stick | Motors M1 M2 M3 M4 | Roll demand* | Measured roll |
|---|---|---|---|---|
| 6.0 s | 1016 | 1240 1180 1190 1229 | −99 | +1.6° |
| 9.0 s | 1071 | 1326 1180 1181 1302 | −267 | +1.6° |
| 12.5 s | 1125 | 1416 1199 1180 1377 | −414 | +1.5° |
| 14.5 s | 1172 | 1499 1237 1180 1465 | **−547** | +1.5° |
| 16.0 s | 1200 | 1503 1251 1203 1451 | −500 | +0.1° |
| 18.0 s | 1243 | 1510 1359 1307 1437 | −281 | **−2.4°** |

\*Roll demand = (M2+M3) − (M1+M4): negative = "roll left" (right motors M1/M4 pushed up, left motors M2/M3 pushed down).

- The board read **+1.6° roll (right side low)** while sitting on the floor, and the target was 0°.
- The throttle was crept up over ~13 s. The roll-left demand grew steadily from −99 to −547, and **both left motors were stuck at
  their minimum (1180 µs = `MOT_SPIN_MIN` 0.18)**.
- At ~15.5 s the right side got light, the drone **rolled about 4° left** (+1.6° → −2.4°), and the tilted thrust pushed it sideways.

The same pattern appears in every attempt (mean motor mix while throttle > 8 %):

| Log | Roll mix | Pitch mix | Yaw mix | Samples with a motor at minimum |
|---|---|---|---|---|
| 1 | −128 | −32 | −20 | 6 |
| 5 | −292 | +15 | +132 | 9 |
| 7 | −108 | −70 | +105 | 0 |
| 8 | −145 | −144 | +140 | 12 |

**Roll mix is negative (roll-left) in all four attempts**, so the drone should slide **to the left** every time
(in log 8 it is also nose-down, so it should slide **forward-left, toward motor 3**). Please confirm this matches what you see.

### 3. Small contributing factors (not the main cause)
| Finding | Value | Effect |
|---|---|---|
| Board vs frame level | Today, on your levelled frame: **roll +1.04°, pitch −0.37°** (`AHRS_TRIM_X` −0.0005, `AHRS_TRIM_Y` −0.0065 rad) | The ~1° roll offset is the error the integrator wound up on (+1.6° in log 5 = this offset plus the floor). Redoing Level Horizon removes most of it, but even 0.5° winds up if you creep the throttle. |
| Heading drifts on the ground | Yaw estimate drifted 200° → 133° while sitting still (log 8); `COMPASS_OFS_X` **−820** (large) | The internal compass sees strong interference (power module/PDB/ESC wires under the Pixhawk). The yaw integrator also winds up (yaw mix +100…+400), which uses up motor range. Redo compass calibration away from steel; consider an external compass. |
| Board moved during boot | Logs 3 and 4: "PreArm: Gyros not calibrated"; logs 1 and 8: "PreArm: EKF attitude is bad", "DCM Roll/Pitch inconsistent 10 deg" | Keep the drone **completely still for ~10 s after plugging in the battery** (gyro calibration at boot). |
| Vibration | VibeZ peaks: 37 (log 1), 27, 18, 21 | Log 1 is above the 30 m/s² guideline. Check prop balance and tightness. |

---

## The project parameter file has NOT been loaded

`ardupilot/params_pushpak.parm` differs from the board in 50 places. The ones that matter for flying safely now:

| Parameter | On the board | Project file | Consequence now |
|---|---|---|---|
| `RC5_OPTION` | **0** | 31 | **SwA kill switch does nothing.** |
| `FLTMODE_CH` / `FLTMODE1..6` | 5 / all **0** | 6 / 0,0,5,5,5,4 | Every switch position is Stabilize. |
| `BATT_MONITOR` | **0** | 4 | No battery voltage in QGC or the logs, and no low-battery failsafe. |
| `LOG_DISARMED` | **0** | 1 | Logs only while armed (bench tests are not recorded). |
| `FS_THR_ENABLE` | 1 | 3 | RC loss → RTL (no GPS, so it falls back to Land). |
| `ATC_ANGLE_MAX` | 30 | 20 | Bigger allowed tilt. |
| `MOT_THST_HOVER` | 0.35 | 0.45 | Hover point not learned yet. |
| EKF/flow/rangefinder/GPS | GPS sources, no flow, no rangefinder | flow + MAVLink range finder | Needed only for Loiter/Guided with the Pi. Loading these makes pre-arm fail ("Rangefinder 1: No Data") unless the Pi is running. |

Also: `RC4_MIN/MAX` are still the defaults 1100/1900 although the stick sends 1001–2000 (the yaw channel was not captured by the
radio calibration), and `RC5..8` were never calibrated.

---

## Changes applied to the board (2026-11-30, over USB, disarmed, then rebooted and verified)
| Parameter | Before | After | Why |
|---|---|---|---|
| `RC5_OPTION` | 0 | **31** | SwA (ch5) = Motor Emergency Stop (kill switch) |
| `FLTMODE_CH` | 5 | **6** | Required: ArduCopter refuses to arm if the mode channel also has an RC option ("Mode channel and RC5_OPTION conflict"). All `FLTMODE1..6` are still 0 = Stabilize, so flying behaviour is unchanged. |
| `BATT_MONITOR` | 0 | **4** | Analog voltage + current from the power module. Created `BATT_VOLT_PIN 2`, `BATT_CURR_PIN 3`, `BATT_VOLT_MULT 10.1`, `BATT_AMP_PERVLT 17` (defaults, **not calibrated yet**). |
| `LOG_DISARMED` | 0 | **1** | Log bench tests too. |

Second change (AltHold take-off), also verified after a reboot:

| Parameter | Before | After | Why |
|---|---|---|---|
| `FLTMODE4`, `FLTMODE5`, `FLTMODE6` | 0 | **2** (AltHold) | SwC middle (1500) and front (2000) = AltHold. SwC back (1000) = `FLTMODE1` = Stabilize. |
| `PILOT_SPD_UP` | 2.5 | **0.5** m/s | Gentle climb at full stick for tethered tests |
| `PILOT_SPD_DN` | 0 (= use 2.5) | **0.3** m/s | Gentle descent |

Switch/stick check over USB: SwA back = 1000 = RUN, SwA front = 2000 = STOP; roll right = 1999 ✔; pitch forward = 1995 with `RC2_REVERSED 1` ✔.

`params_pushpak.parm` was **not** loaded. The old values are in `board_dump_2026-11-30/fc_params.parm`.

## Fix (in order)

1. **Make the kill switch work before any more powered tests** (QGC → Vehicle Setup → Parameters → `RC5_OPTION` = **31** → Save).
   On the FS-i6X, *Functions setup → Aux. channels → Channel 5 = SwA*. Check in Vehicle Setup → Radio that channel 5 jumps above 1800 when SwA is flipped.
   Test it on the ground with the props off: arm, flip SwA, and the motors must stop. Also set `BATT_MONITOR` = 4 (reboot, then
   Vehicle Setup → **Power** to calibrate the voltage) and `LOG_DISARMED` = 1.
2. **Redo the radio calibration** (Vehicle Setup → Radio → Calibrate), moving the **yaw stick fully both ways** and every switch through its full range.
3. **Keep it still at power-up**, then redo **Level Horizon** on a levelled frame and the **compass calibration** away from steel (Vehicle Setup → Sensors).
4. **Take off decisively, never creep the throttle:**
   - Arm, then move the throttle in **one smooth motion (~1 s) to just above mid-stick (55–60 % stick)**. Mid-stick is only 35 % output on your board, so the drone needs **more than half stick** to leave the ground.
   - As soon as it is off the ground, ease back to about mid-stick and correct the drift with the right stick.
   - If it starts to slide or tip while still on the ground, **put the throttle back to zero** (this resets the integrators), wait 2 s and try again. Don't hold it at part throttle.
   - Optionally take off in **AltHold** (set one `FLTMODEx` = 2): ArduCopter keeps the controller relaxed on the ground and takes off by itself once the stick is above mid-stick. You still correct horizontal drift with the right stick.
5. After the first real hover, check `MOT_THST_HOVER` (`MOT_HOVER_LEARN 2` saves it) and send me the new log.

## References
- ArduCopter 4.7.3 Stabilize mode source (I-terms reset only at zero throttle): https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/mode_stabilize.cpp
- ArduCopter 4.7.3 AltHold mode source (relaxed while `Landed_Pre_Takeoff`): https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/mode_althold.cpp
- ArduPilot, Takeoff Throttle Ramp ("Very long values leave the vehicle sitting on the ground at part thrust for longer, which can cause it to tip over…"): https://ardupilot.org/copter/docs/takeoff-throttle-ramp.html#parameters
- ArduPilot, Setting Hover Throttle (`MOT_THST_HOVER`, learning, `CTUN.ThO`): https://ardupilot.org/copter/docs/ac_throttlemid.html
- ArduPilot, Auxiliary functions (`RCx_OPTION` table, triggers above 1800 µs): https://ardupilot.org/copter/docs/common-auxiliary-functions.html
- ArduPilot, Accelerometer calibration / level: https://ardupilot.org/copter/docs/common-accelerometer-calibration.html
- ArduPilot, When Problems Arise: https://ardupilot.org/copter/docs/common-when-problems-arise.html
- QGC, ArduPilot Sensors (Level Horizon, compass): https://docs.qgroundcontrol.com/master/en/qgc-user-guide/setup_view/sensors_ardupilot.html
