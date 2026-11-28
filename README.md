# Pushpak Vimaan: Vision-Based Terrain Clearance (EC4.402 Project 3)

A quadcopter that flies a cardboard terrain course autonomously, holding a constant **20 cm, then 10 cm** clearance, measured with an **Arducam OV9281 stereo camera** (plus an 850 nm IR dot projector) on a Raspberry Pi 5, with a Pixhawk 2.4.8 running **ArduCopter 4.7** (switched from PX4 on 2026-11-28, see `ardupilot/PARAMS_NOTES.md`).

- **`CHAT_SUMMARY.md`**: requirements, final component list, engineering numbers, decisions.
- **`PLAN.md`**: the overnight build plan for the two Claude Code sessions (A = Vansh, B = Ravi).
- **`ardupilot/`**: ArduCopter parameters (`params_pushpak.parm`) and why each value is set.
- **`reports/technical_report_draft.md`**: the technical report draft (ArduCopter SITL results, `[HW]` placeholders).
- **`problem-statement/`**: course brief and lab guidelines.

Quick start (laptop):
```bash
python -m pytest                 # unit + closed-loop tests (Python vehicle model)
sitl/ardupilot.sh build          # once: ArduCopter 4.7.3 SITL Docker image (~20 min)
sitl/verify_all.sh               # ArduCopter SITL acceptance -> reports/verification/
```
QGroundControl connects to the SITL on UDP 14550 (and to the drone over USB or a telemetry radio on TELEM1).
