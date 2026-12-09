# ArduCopter parameter notes (A5)

File: `ardupilot/params_pushpak.parm` (ArduPilot `.parm` format, **ArduCopter 4.7.3**, the same version as the SITL image).
Load it in QGC (*Vehicle Setup → Parameters → Tools → Load from file*) or Mission Planner (*Config → Full Parameter List → Load from file*).
Load it **twice with a reboot in between**: `RNGFND1_*` and `VISO_*` only appear after `RNGFND1_TYPE` / `VISO_TYPE` are set and the board has rebooted.
Check: `python -m tools.load_params ardupilot/params_pushpak.parm --url <url> --check-only`.

## Why ArduPilot (switched from PX4 v1.14 on 2026-11-28)
The Pixhawk 2.4.8 clones often have only 1 MB of usable flash. PX4 v1.14 needs the 2 MB `fmu-v3` build. ArduPilot ships an official 1 MB build (`Pixhawk1-1M`) as well as `fmuv3`, so the flash risk is gone. Everything else (sensors, the Pi, the RC) is unchanged.

## Order on the real Pixhawk 2.4.8
1. In QGC *Firmware*, choose **ArduPilot → ArduCopter → 4.7.3**, board **fmuv3**. If QGC or the bootloader reports 1 MB of flash, use **Pixhawk1-1M** instead.
   Use 4.7.x: the parameter names below are the 4.7 ones (4.7 renamed e.g. `ANGLE_MAX` → `ATC_ANGLE_MAX` in degrees, `WPNAV_SPEED` → `WP_SPD` in m/s, `SYSID_MYGCS` → `MAV_GCS_SYSID`).
2. Frame: *Quad X* (`FRAME_CLASS 1`, `FRAME_TYPE 1`), reboot.
3. Sensor calibration: accelerometer, compass (yaw source; do it away from steel), level horizon.
4. Radio calibration for the FS-i6X, then set the switches (below).
5. Load this params file, reboot, load it again, reboot, then run `--check-only`.
6. ESC calibration (30 A ESCs), then a motor order/direction check (**props are on: treat it as a live flight**, drone held down or tethered, everyone clear) (QGC *Motors* page / Mission Planner *Motor Test*).

## Design decisions
| Topic | Setting | Why |
|---|---|---|
| Height reference | `EK3_SRC1_POSZ 1` (baro), `EK3_RNG_USE_HGT -1` | Brief: vision is the primary *terrain* measurement; the height state stays on the baro so a vision glitch cannot yank the altitude estimate (in PX4 SITL, range-as-height made the height run away by ±1.5 m). |
| Vision range | `RNGFND1_TYPE 10` (MAVLink), `RNGFND1_ORIENT 25` (down), 0.01–1.0 m | The Pi sends the vision (ArUco) clearance as `DISTANCE_SENSOR` at 20 Hz. ArduPilot only logs it (`RFND`); with no optical flow nothing in the EKF uses it. |
| No autopilot terrain following | `SURFTRAK_MODE 0`, `WP_RFND_USE 0` | Only the Pi's controller flies by the clearance. With `WP_RFND_USE 1`, ArduCopter would measure the GUIDED take-off height with the vision range. |
| Horizontal | `EK3_SRC1_POSXY 6` (external navigation), `EK3_SRC1_VELXY 0`, `VISO_TYPE 1`, `GPS1_TYPE 0`, `FLOW_TYPE 0` | Indoor, **no MTF-01 / no optical flow** (2026-12-01): the drone's x, y come from the ArUco markers (`flight/marker_position.py`, median over the visible markers, tape-measured X/Y map in `config/markers_course.yaml`) as `VISION_POSITION_ESTIMATE`. `VISO_DELAY_MS 50` = camera-to-message delay (measure on the Pi). No marker in view = no position: the EKF failsafe lands (`FS_EKF_ACTION 1`). Verified in ArduCopter SITL (`sitl/verify_nomocap.sh`). |
| EKF origin | sent by the Pi (`SET_GPS_GLOBAL_ORIGIN`, `flight/bridge.py`) | Without GPS, ArduPilot has no local position and refuses GUIDED until an origin is set. |
| TF-Luna | **on a Pi UART only, logged** | ArduPilot's MAVLink range finder takes *every* `DISTANCE_SENSOR` it receives, so a LiDAR on the Pixhawk could mix with the vision range, which the brief forbids. `flight/tfluna.py` reads it on UART3 and only logs it (0.2 m minimum range, ±6 cm: a rough cross-check in 20 cm mode). (The MTF-01 rows below are history: it is not available.) |
| Companion loss | `GUID_TIMEOUT 0.5`; `FS_GCS_ENABLE 5` (Land) on `MAV_GCS_SYSID 245` (the Pi), `FS_GCS_TIMEOUT 2` | Pi crash or cable pull: setpoints stop, ArduCopter holds; if the Pi's heartbeat is gone for 2 s it lands. `FS_OPTIONS 16`: no action in pilot modes. |
| Pilot takeover | mode switch to Loiter / Stabilize | GUIDED has **no stick override** (unlike PX4 `COM_RC_OVERRIDE`). The pilot takes over by flipping SwC. The mission then aborts and stops sending. **Practise this.** |
| RC loss | `FS_THR_ENABLE 3` (Land) | No GPS, so no RTL. |
| Battery | 3S, low 10.5 V, critical 10.2 V, both Land | 2× 3S 3300 mAh. |
| Arming | `ARMING_NEED_LOC 0`, `ARMING_MAGTHRESH 0` | Indoor flight; the field-strength check trips near steel. |
| Limits | `WP_SPD 0.5`, `WP_SPD_UP 0.5`, `WP_SPD_DN 0.3`, `ATC_ANGLE_MAX 20`, `LAND_SPD_MS 0.3` | Low and slow over boxes; the mission itself uses ≤ 0.25 m/s. |
| Logging | `LOG_DISARMED 1` | Every bench test produces a `.bin` for `tools/analyze_logs.py --bin` (or MAVExplorer / Mission Planner). |

## Take-off in GUIDED (found in ArduCopter SITL)
- ArduCopter does not lift off from GUIDED velocity setpoints. The mission sends **`MAV_CMD_NAV_TAKEOFF`** to setpoint + 5 cm, clamped to 0.15–0.40 m.
- A velocity setpoint sent during the ~3 s motor spool-up **cancels** the take-off while the drone is still on the ground. So the mission sends no setpoints until it is above 80 % of the take-off height; after that the clearance controller takes over.
- The MAVLink range finder fails pre-arm with "Rangefinder 1: No Data" until the Pi streams the clearance. On the drone, `flight/main.py` streams from boot.

## RC switches (FS-i6X, CHECK ON HARDWARE after radio calibration)
- SwA → ch5 → `RC5_OPTION 31` (motor emergency stop: motors off immediately; test on the ground first).
- SwC (3-pos) → ch6 → `FLTMODE_CH 6`: up = **Stabilize** (`FLTMODE1 0`), middle = **Loiter** (`FLTMODE4 5`), down = **Guided** (`FLTMODE6 4`).
  The Pi mission starts only when the drone is armed **and** in Guided.
- On the FS-i6X, assign AUX channels 5/6 to SwA/SwC in *Functions setup → Aux. channels*.

## Values that need checking on the real board
- `RNGFND1_POS_Z 0.15`: the vision range is measured from the **gear bottom**. Set this to the gear bottom's height below the Pixhawk (FRD, positive down). Measure it.
- `RNGFND1_POS_X 0.10`: camera 10 cm ahead of the centre (from `config/drone.yaml`). Measure it.
- `FLOW_POS_X/Y`: MTF-01 position relative to the Pixhawk. Measure it.
- `FLOW_ORIENT_YAW 0` and the flow sign: run the "flow vs attitude" check before flying (tilt the drone by hand; in the log, `OF.flowX/Y` and `OF.bodyX/Y` must agree). If they don't, set `FLOW_ORIENT_YAW`. (Only if an optical-flow sensor is ever fitted; there is none now.)
- `MOT_THST_HOVER 0.45`: guess for 2212 1000KV + 10×4.5 on 3S at ~1.4 kg. `MOT_HOVER_LEARN 2` refines and saves it during the first hovers (check `CTUN.ThH` in the log).
- `EK3_FLOW_DELAY 20` ms: flow latency from MicoAir; the vision latency must be measured on the Pi (log timestamps). EKF3 has no range-finder delay parameter.
- `BATT_*`: calibrate the voltage/current sensor of the power module first (`BATT_VOLT_MULT`, `BATT_AMP_PERVLT`).
- `SERIAL2_BAUD 921`: the Pi uses `/dev/serial0,921600` (`flight/main.py --url`).
- Compass: indoor steel can upset the magnetometer. If yaw is poor, re-calibrate away from steel, or move the GPS/compass mast higher.

## SITL (verified 2026-11-28, ArduCopter 4.7.3, built-in X-quad physics, Docker)
- `sitl/fresh_ardupilot.sh` loads `params_pushpak.parm` + `params_sitl_overrides.parm` in two passes with reboots.
  `--check-only` then reports **every** parameter as present. The only mismatches are the 5 values the SITL overrides change on purpose: GPS on, flow off (`EK3_SRC1_POSXY/VELXY 3`, `GPS1_TYPE 1`, `FLOW_TYPE 0`), and the SITL hover throttle 0.39.
- Measured GUIDED vertical response: first-order lag τ ≈ 0.35 s. Hover drift is about 0.8 cm/s after take-off and ±0.3 cm/s later, much smaller than PX4 SITL's (up to 6.6 cm/s). The controller's observer uses τ = 0.35 s.
- Ground truth for the fake clearance is `SIM_STATE`. Its positions are quantised to 1 cm, but its velocities are exact, so `flight/bridge.py` fuses the two to get mm resolution.
