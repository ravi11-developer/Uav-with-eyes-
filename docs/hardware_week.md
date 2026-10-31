# Hardware week schedule (parts arrive ~Tue 3 Nov 2026)

Roles: **V** = Vansh (state estimation, flight), **R** = Ravi (vision), **P** = Priyanshu (mission, testing).
Each day ends with a 10-minute log review and a git push of logs + notes.

| Day | Date | Goals | Who | Done when |
|---|---|---|---|---|
| 1 | Tue 3 Nov | **Pi setup** (`pi/setup_pi.sh`), clone the microSD. **Frame build**: arms, motors, ESCs, PDB, landing gear. Check day-1 risks: Arducam HAT on the Pi 5, PX4 flash on the 2.4.8 clone. | R: Pi + cameras. V + P: frame | `rpicam-still` shows both views. Frame complete, props off. PX4 v1.14 flashed (or ArduPilot fallback decided). |
| 2 | Wed 4 Nov | **Electronics**: Pixhawk, power module, UBEC, receiver, MTF-01, wiring per `docs/wiring.md`. QGC: airframe, sensors, radio, params (`px4/params_pushpak.params`), ESC calibration, motor test. | V + P | Checklist T0 passes. |
| 3 | Thu 5 Nov | **Camera calibration** (B2 script, checkerboard), focus lock at 30 cm. **Tethered manual hover** in Position mode (T3). Update `MPC_THR_HOVER`. | R: calibration. V + P: hover | T1 and T3 pass. |
| 4 | Fri 6 Nov | **Camera + Pi fitted** on the drone (mount at 60°). **Measure the lens height above the gear bottom (design 120 mm, likely ≈ 106 mm) and the offset ahead; set `config/drone.yaml`** before any vision test. **Props-off hand-carry** of the clearance reading (T2), with and without the IR projector. MTF-01 ToF vs vision. | all | T2 passes. |
| 5 | Sat 7 Nov | **20 cm flights** T4 → T7: flat, boxes, ramp. Tune `kp/ki/kd` if needed (one change at a time). | all | T4–T7 pass. |
| 6 | Sun 8 Nov | **15 cm → 10 cm** T8 → T10. Failure tests T11. | all | T10 passes (or best result documented with numbers). |
| 7 | Mon 9 Nov | **Buffer**: repeat runs for statistics, video of the full 10 cm course, log analysis, report figures. | all | Logs + video + analysis in the repo. |

## Day-1 risk checks (do first)
1. **Arducam CamArray HAT on the Pi 5**: `rpicam-hello --list-cameras`. Pi 4 support is confirmed; if the Pi 5 fails, use a Pi 4 with the kit's 15→22-pin cable.
2. **PX4 on the Pixhawk 2.4.8 clone**: try `px4_fmu-v3_default`. If the flash is 1 MB only, use ArduPilot (the PX4 param file then needs translating).
3. **MTF-01**: does PX4 see `OPTICAL_FLOW_RAD`? Which `distance_sensor` instance is used for the terrain estimate (see `px4/PARAMS_NOTES.md`)?
4. **Cardboard texture**: run the vision pipeline on the real course, with and without the projector.
5. **Vibration**: check the PX4 log after the first hover (`vehicle_imu` clipping, accel vibration < 30 m/s²).

## Spares and what to do after a crash
- Props: replace any touched prop. Arms: 2 spare. Landing gear: 2 sets. ESC/motor: 1 spare each.
- After any crash: UBEC voltage, camera mount angle (60°), focus mark, ribbon cables seated, then the full pre-flight checklist.
