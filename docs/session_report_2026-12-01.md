# Session report: all logs on the Pixhawk (read 2026-12-01)

Everything was read over USB, read-only. Nothing was changed on the board, nothing was armed, and no motor was spun.
The logs are in `logs/pixhawk_2026-12-01/` (not in git); the parameter dump and the scripts below are in git history (`Debug/board_dump_2026-12-01/`, removed):
`logs/log_1..16.bin`, `fc_params.parm` (1009 params), `fc_info.json`, and two scripts:
`summarize.py logs/` (one block per log) and `timeline.py logs/log_13.bin` (per-attempt tables).

Logs 1–8 are byte-identical to yesterday's dump (already analysed in `Debug/Diagnosis_Result.md`, now in git history).
**Logs 9–16 are new.**

---

## 1. The headline

**The drone flew twice (log 13, attempts 4 and 5), in AltHold, about 0.3–0.45 m high, for about 4 s and about 7.5 s.**
The AltHold take-off fixed yesterday's ground slide: while the stick was below the take-off point, all four motors stayed
equal at idle (1150–1210 µs) and nothing wound up. The drone lifted off by itself as soon as the stick passed **~1585 µs**.

Problems found:
1. **In attempt 5 the disarm gesture (throttle down + yaw left) was used in the air.** ArduCopter can't disarm in the air,
   so the gesture just **spun the drone ~150° to the left**. The kill switch then dropped it from about 0.25 m.
2. **It rolls left on every lift-off (−2.5° to −3°).** In the air the left motors and **M2 (rear-left)** work hardest all the time:
   the drone is **left-heavy** or a left motor/prop is weak.
3. **Constant yaw imbalance:** the heading stayed 6° off target for 4 s even though the controller was pushing hard (yaw mix +130…+190).
4. **The battery was only ~40 % charged** (10.98 V at rest, 3.66 V/cell) and dropped to **9.77 V** under load.
5. **The compass still isn't calibrated** (offsets unchanged, `COMPASS_OFS_X` −820), plus a new warning:
   "PreArm: Check mag field: 162, max 875, min 185".

---

## 2. Every session (in order)

| Log | Length | Power | What happened | Armed? |
|---|---|---|---|---|
| 1–8 | — | — | Yesterday: motor tests (2, 3, 4, 6) and 4 Stabilize take-off attempts that slid (1, 5, 7, 8) | see Diagnosis_Result.md (git history) |
| **9** | 534 s | USB, battery briefly (max 11.15 V) | Radio found (PPM). **Kill switch toggled 8×**, works ("RC5: MotorEStop HIGH/LOW", arming refused while STOP). Radio calibration. Battery voltage calibration (`BATT_VOLT_MULT` 10.1 → 9.97). Reboot at 287 s. | No |
| **10** | 637 s | USB only | Radio calibration ("RC calibrating"), kill switch tested again. | No |
| **11** | 456 s | USB only | **Level Horizon done**: "Trim OK: roll=0.94 pitch=−0.85". | No |
| **12** | 785 s | USB only | **Mode switch tested**: AltHold at 94 s, Stabilize at 289 s. **Arming refused** at 108 s: "Battery 1 low voltage failsafe" (no battery, which is correct). More radio calibration, reboot at 440 s. | No (refused) |
| **13** | 266 s | **Battery 10.98 V** | **The flight session: 5 armings in AltHold, 2 real lift-offs.** Details below. | **Yes ×5** |
| **14** | short | Battery 10.94 V | Powered up in AltHold, nothing else. | No |
| **15** | 45 s | Battery 10.95 V | Armed in AltHold for 10 s, throttle never raised (max 1046), disarmed with the stick. | Yes, 10 s on the ground |
| **16** | 127 s | USB only | Today's USB connection (this download). | No |

Board counters since yesterday: `STAT_FLTCNT` 79 → **81** (= the 2 lift-offs), `STAT_FLTTIME` +17 s, 8 more boots.

---

## 3. Log 13: the five attempts

Take-off point in AltHold: mid-stick ≈ 1484 µs (RC3 1000–1968) + dead-zone `THR_DZ` 100 → **climb starts above ~1585 µs**.
Between ~1385 and ~1585 the stick means "hold height"; below ~1385 it means "descend".

| # | Armed | Max throttle stick | What happened | How it ended |
|---|---|---|---|---|
| 1 | 7.4 s | 1077 | Idle only. | Disarmed with the stick |
| 2 | 19.2 s | 1271 | Stick crept up but stayed below centre → stayed on the ground (correct). | **Kill switch**, then auto-disarm |
| 3 | 24.9 s | 1359 | Same, stayed on the ground. | Auto-disarm (10 s at zero throttle) |
| 4 | 26.8 s | 1585 | **Lift-off at 15.5 s** when the stick reached 1585. Rolled −3° left; you pulled the stick down within 1.5 s. Climbed ~0.3 m, descended, **landed hard at 19.0 s** (3.4 g impact, motors cut to idle at once). Land detected 20.6 s. | Disarmed with the stick on the ground ✔ |
| 5 | 20.1 s | 1595 | **Lift-off at 11.9 s**, rolled −2.5° left. Stick back to ~1447 (hold) → **held height well for ~3.5 s** (±10 cm). Right roll at 15.5 s → +7.5° roll, then centred. 16.7 s: throttle fully down (descend). **17.0–18.8 s: yaw stick left, then full left** with throttle down = the disarm gesture, **in the air** → the drone yawed from 239° to 88°. 19.4 s: **kill switch** while still ~0.25 m up → dropped. | Kill switch in the air; battery unplugged while armed |

### Numbers from the two flights

| | Attempt 4 | Attempt 5 |
|---|---|---|
| Time in the air | ~4 s | ~7.5 s |
| Height (EKF) | ~0.3 m | ~0.25–0.45 m |
| Throttle out in hover (CTUN.ThO) | 0.25–0.30 | **0.28 mean** (0.21–0.36) |
| Mean motors M1 / M2 / M3 / M4 (µs) | 1551 / **1593** / 1497 / 1454 | 1560 / **1601** / 1537 / 1494 |
| Roll mix (M2+M3)−(M1+M4) | **+85** (left side working harder) | **+83** |
| Pitch mix | +2 (balanced) | +2 (balanced) |
| Yaw mix (M1+M2)−(M3+M4) | **+193** | **+130** |
| Roll range | −3.0 … +0.3° | −2.5 … +7.5° (the +7.5° was your right-stick input) |
| Vibration VibeZ in the air | ~20–24 | ~20–27 (limit 30) |
| Accelerometer clipping | 1 | 9 in total (low) |
| Battery under load | 10.13 V at 8.8 A | **9.77 V at 11.8 A** |

Motor layout (QUAD/X): M1 front-right, M2 rear-left, M3 front-left, M4 rear-right.

**What these mean**
- **The hover throttle is only ~0.28**, below the 0.35 the board assumes (`MOT_THST_HOVER`). That means a lot of power margin.
  The new value wasn't saved because neither flight ended with a normal landing and disarm
  (`MOT_HOVER_LEARN` 2 saves it on disarm after a hover).
- **Roll mix +85 and yaw mix +130…+190 in both flights:** the controller keeps pushing the left side, and the rear-left
  motor (M2) more than any other. The drone **rolled left at both lift-offs** for the same reason. Possible causes:
  the battery or other mass sits to the left of centre, the M2 prop is damaged, loose or the wrong type, or a motor isn't
  vertical (a twisted arm or motor mount causes the yaw imbalance too). The heading stayed 6° off target for 4 s in attempt 5,
  so yaw authority is partly used up by this.
- **The barometer (BAlt) swings by ±0.5 m and drifted up to +2.4 m in flight** because of prop wash. The EKF altitude stayed
  sensible, so the height hold worked, but it will be noisier than it needs to be.
- The `ThO = 1.00` in the summary comes **after** the kill switch, when the motors were already stopped. It's an artefact, not a real full-throttle event.

---

## 4. What changed on the board since yesterday (parameter diff)

| Parameter | Yesterday | Now | Meaning |
|---|---|---|---|
| `AHRS_TRIM_X` / `_Y` | −0.0005 / −0.0065 | **0.0165 / −0.0150** | Level Horizon redone (roll +0.94°, pitch −0.86°). On the ground before arming, the board now reads roll ~0.2°, pitch ~0.1° ✔ |
| `BATT_VOLT_MULT` | (10.1 default) | **9.97** | Voltage calibrated ✔. `BATT_AMP_PERVLT` is still the default 17 (current not calibrated). |
| `RC4_MIN/MAX` | 1100 / 1900 | **1001 / 2000** | Yaw now calibrated ✔ |
| `RC5..8_MIN/MAX` | 1100 / 1900 | **1000 / 2000** | Switches calibrated ✔ |
| `RC1_MIN`, `RC2_MAX`, `RC3_MAX` | 1001, 1997, 1961 | 1002, 1993, 1968 | Re-calibrated (small changes) |
| `INS_GYROFFS_*` | | small changes | Normal (gyro calibration at each boot) |
| `MAV1_*` stream rates | | all 4 Hz | Set by QGC, harmless |
| `RC5_OPTION`, `FLTMODE*`, `BATT_MONITOR`, `LOG_DISARMED`, `PILOT_SPD_*` | | | Yesterday's changes, still in place ✔ |
| `COMPASS_OFS_X/Y/Z` | −820 / 300 / −340 | **unchanged** | **Compass calibration still not done** |

---

## 5. What to do next (props stay on, so do all bench work with the flight battery unplugged)

1. **Charge the battery to 12.6 V** (3S full) before the next flight. Today it started at 10.98 V and sagged to 9.8 V.
2. **Landing and disarming (most important):**
   - Land with the throttle **below ~1/3** (descend), and **keep the yaw stick centred**.
   - After touch-down, hold the throttle **fully down** for 1–2 s until the motors drop to idle (= landed). **Only then** use
     the disarm gesture (down-left).
   - The down-left gesture **doesn't work in the air**. It only turns the drone left.
   - Use the kill switch only in an emergency. It drops the drone.
3. **Find the left-heavy / M2 imbalance** (battery unplugged):
   - Put the battery exactly on the centre line and check the drone balances on two fingers under the centre, both
     left-right and front-back.
   - Check the **M2 prop (rear-left)**: no chips or cracks, the right type (same as M1, the other CCW motor), and the prop nut tight.
   - Look at each motor from the front and the side: all four must be vertical, with no twisted arm or mount.
   - Swap the M2 and M1 props (both CCW). If the extra effort moves to M1 in the next log, the prop was the cause.
4. **Compass calibration** (QGC → Vehicle Setup → Sensors → Compass), outdoors or away from steel, battery unplugged, USB only.
   If the "mag field" warning comes back afterwards, the internal compass is too close to the power wires and an
   external GPS/compass module is the real fix.
5. **Shield the barometer from prop wash:** a piece of open-cell foam over the Pixhawk's baro vent/case opening.
6. **Next flight:** same as today's attempt 5. Push the stick clearly past centre (to ~3/4) to lift off, return to centre to hold,
   then hover 20–30 s, land and disarm as in step 2. A clean landing + disarm lets the board save the learned hover throttle (~0.28).
   Then connect USB and I'll read the new log.
