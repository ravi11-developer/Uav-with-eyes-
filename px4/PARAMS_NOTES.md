# PX4 parameter notes (A5)

File: `px4/params_pushpak.params` (QGroundControl format, PX4 **v1.14**).
Load: QGC → Vehicle Setup → Parameters → Tools → *Load from file*, then reboot.
Check: `python -m tools.load_params px4/params_pushpak.params --url <url> --check-only`.

## Order on the real Pixhawk 2.4.8
1. Flash PX4 v1.14 (`px4_fmu-v3_default`). The 2.4.8 clones often report 1 MB flash. If QGC says the board is
   FMUv2 or the flash is too small, use the `fmu-v3` build (it uses the full 2 MB that most clones actually have).
   If that fails too, the fallback is ArduPilot (see CHAT_SUMMARY §4).
2. Airframe: *Generic Quadcopter* (`SYS_AUTOSTART 4001`), reboot.
3. Sensor calibration (accel, gyro, level horizon). Mag calibration is optional indoors (mag is not needed for flow).
4. Radio calibration for the FS-i6X, then set switches (see below).
5. Load this params file, reboot, run `--check-only`.
6. ESC calibration (30 A ESCs), motor order/direction check **with props off**.

## Design decisions
| Topic | Setting | Why |
|---|---|---|
| Height reference | `EKF2_HGT_REF 0` (baro), `EKF2_RNG_CTRL 0` | Brief: vision is the primary *terrain* measurement; height state stays on baro so a vision glitch cannot yank the altitude estimate. |
| Height above ground | `EKF2_TERR_MASK 1` (range finder only) | The only range finder PX4 sees is the Pi's **vision DISTANCE_SENSOR**. It feeds the terrain estimate, which also scales optical flow. |
| MTF-01 ToF | must **not** reach the EKF | Rule from the brief. MTF-01 (MAVLink mode) sends both `OPTICAL_FLOW_RAD` and `DISTANCE_SENSOR`. See "MTF-01 wiring choice" below. |
| Flow | `EKF2_OF_CTRL 1`, `SENS_FLOW_MINHGT 0.08` | Position hold over boxes. Min height 8 cm so the 10 cm mode stays inside the flow's valid range. |
| Offboard loss | `COM_OF_LOSS_T 0.5`, `COM_OBL_RC_ACT 5` (Hold) | Pi crash / cable pull → hover in place, pilot takes over. |
| RC override | `COM_RC_OVERRIDE 3` | Moving the sticks in OFFBOARD hands control back to the pilot. |
| RC loss | `NAV_RCL_ACT 3` (Land) | No GPS, so no RTL. |
| Battery | 3S, low 20 % / crit 12 % / emergency 7 %, action Land | 2× 3S 3300 mAh. |
| Arming | `COM_ARM_WO_GPS 1`, `EKF2_GPS_CTRL 0` | Indoor flight. |
| Limits | `MPC_XY_VEL_MAX 0.5`, `MPC_Z_VEL_MAX_UP 0.5`, `MPC_TILTMAX_AIR 20` | Low and slow over boxes; the mission itself uses ≤ 0.25 m/s. |
| Logging | `SDLOG_MODE 1` (from boot), `SDLOG_PROFILE 3` | Every test produces a ULog for `tools/analyze_logs.py`. |

## MTF-01 wiring choice (CHECK ON HARDWARE)
- **Option A (default in the params):** MTF-01 → Pixhawk TELEM1 (MAVLink, 115200, `MAV_0_CONFIG 101`).
  PX4 then also receives the MTF-01 `DISTANCE_SENSOR`. With `EKF2_RNG_CTRL 0` it is not a height source, but the
  terrain estimator may use *any* downward range sensor. **Check on day 1** in QGC MAVLink Inspector / `listener distance_sensor`
  which instance the EKF uses. If the MTF-01 range is used: switch the MTF-01 to *flow-only* output in MicoAssistant if it
  offers that, or use option B.
- **Option B (guaranteed):** MTF-01 → a Pi 5 UART (e.g. `dtoverlay=uart2-pi5`). The Pi logs the ToF as ground truth and
  forwards only `OPTICAL_FLOW_RAD` to PX4 over TELEM2. Needs a small forwarding addition in `flight/bridge.py` (backlog).
- MicoAir's own PX4 guide (written for 1.11–1.13): `MAV_x_CONFIG = TELEMn`, `MAV_x_MODE = Normal`, `SER_TELn_BAUD = 115200`,
  `SENS_FLOW_ROT = No rotation`, flow enabled in the EKF. Confirm the flow orientation with the "flow vs attitude" check
  (tilt the drone by hand, flow and gyro must agree) before flying.

## RC switches (FS-i6X, CHECK ON HARDWARE after radio calibration)
- SwA → ch5 → `RC_MAP_KILL_SW 5` (kill = motors off immediately; test on the ground first).
- SwC (3-pos) → ch6 → `RC_MAP_FLTMODE 6`: up = Stabilized (`COM_FLTMODE1 8`), middle = Position (`COM_FLTMODE4 2`),
  down = **Offboard** (`COM_FLTMODE6 7`). The Pi mission starts only when armed **and** in Offboard.
- The FS-i6X needs AUX channels 5/6 assigned to SwA/SwC in *Functions setup → Aux. channels*.

## Values that need checking on the real board
- `EKF2_RNG_POS_Z`: the vision range is measured from the **gear bottom**, so set it to the gear bottom's height below the Pixhawk (FRD, positive down, ≈ +0.15 m on this frame). Measure it.
- `MPC_THR_HOVER 0.45`: guess for 2212 1000KV + 10×4.5 on 3S at ~1.4 kg. Check the hover throttle in the first tethered hover (log `hover_thrust_estimate`).
- `EKF2_RNG_POS_X 0.10`: camera 10 cm ahead of the centre (from `config/drone.yaml`), measure.
- `EKF2_OF_POS_X`: MTF-01 position relative to the Pixhawk, measure.
- `EKF2_RNG_DELAY 60` ms and `EKF2_OF_DELAY 20` ms: vision latency must be measured on the Pi (log timestamps).
- `SER_TEL1_BAUD`, `SER_TEL2_BAUD`: these appear only after `MAV_x_CONFIG` is set and the board is rebooted
  (and don't exist in SITL).
- `CBRK_USB_CHK 197848` lets the drone arm with USB connected (bench tests). Remove for real flights if not needed.
- `COM_ARM_MAG_STR 0` and `EKF2_MAG_TYPE 0`: indoor steel can upset the magnetometer; heading comes from the gyro + mag.

## SITL (verified 2026-10-30, PX4 v1.14.3 Gazebo-classic iris in Docker)
- `tools/load_params` on `params_pushpak.params`: every parameter exists and is accepted **except** `MAV_0_CONFIG`,
  `MAV_1_CONFIG`, `SER_TEL1_BAUD`, `SER_TEL2_BAUD` (no serial ports in SITL, expected).
- `px4/params_sitl_overrides.params` is loaded on top for simulation: GPS on / flow off (the iris has no flow sensor),
  `MPC_THR_HOVER 0.71` (iris). Reboot after loading (`sitl/px4.sh restart`).
- Lesson: PX4's default `EKF2_RNG_CTRL 1` fused our (fake-terrain) DISTANCE_SENSOR as height and the EKF height ran
  away by ±1.5 m. With `EKF2_RNG_CTRL 0` the height stays on the baro. This is exactly the real-drone setting.
- PX4 starts an offboard takeoff only for a velocity setpoint z < −0.3 m/s; the mission uses −0.4 m/s.
