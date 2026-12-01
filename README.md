# Pushpak Vimaan: Vision-Based Terrain Clearance (EC4.402 Project 3)

A quadcopter that flies a cardboard terrain course autonomously, holding a constant **20 cm, then 10 cm** clearance.
The clearance is measured by **one Arducam OV9281 camera reading ArUco markers** glued on the terrain, on a
**Raspberry Pi 4 Model B**. The same markers give the drone its horizontal position indoors (no GPS, no optical flow).
The flight controller is a Radiolink Pixhawk V3.0 (fmuv3) running **ArduCopter 4.7.3** in GUIDED mode.

How the design got here:
- **28 Nov 2026:** PX4 → ArduCopter (Pixhawk flash size, `ardupilot/PARAMS_NOTES.md`).
- **1 Dec 2026:** stereo camera (CamArray HAT on a Pi 5 + IR projector) → one OV9281 + ArUco markers on a Pi 4.
  No MTF-01 optical flow; the only extra sensor is a TF-Luna, logged only. Why and how:
  `Debug/Indoor_Autonomy_ArUco.md`.

The stereo pipeline (`camera/arducam.py`, `perception/depth.py`, `sim/stereo_renderer.py`,
`clearance_sources/vision.py`, `sitl/run_sil.py`, `reports/perception_report.md`, `reports/verification/`,
`reports/clearance_limit.md`) is kept as **the method tried first**. It still runs in simulation
(`clearance_source: vision`), but it is not what flies.

## Where to look
- **`Debug/Indoor_Autonomy_ArUco.md`**: the current design, hardware list, marker printing and placement, step-by-step test plan.
- **`Debug/Session_Report_2026-12-01.md`**: the latest real-drone flights and the problems to fix first.
- **`reports/nomocap/summary.md`**, **`reports/method_comparison.md`**: ArduCopter SITL results of the ArUco method (markers vs mocap position, stress tests).
- **`reports/technical_report_draft.md`**: the technical report draft (`[HW]` placeholders for hardware results).
- **`ardupilot/`**: ArduCopter parameters (`params_pushpak.parm`) and why each value is set.
- **`docs/`**: wiring, assembly, checklists, hardware test plan.
- **`CHAT_SUMMARY.md`**: the original requirements and decisions (October; history).
- **`problem-statement/`**: course brief and lab guidelines.

## Quick start (laptop)
```bash
python -m pytest                                    # unit + closed-loop tests (Python vehicle model)
python -m sitl.run_aruco --mode 10cm --sim          # ArUco mission on the Python vehicle model (fast)
sitl/ardupilot.sh build                             # once: ArduCopter 4.7.3 SITL Docker image (~20 min)
sitl/verify_nomocap.sh                              # 12 ArduCopter SITL flights, ArUco clearance + marker position -> reports/nomocap/
sitl/verify_stress.sh                               # stress scenarios (see the script header for POSITION/PARAMS/OUT)
```
QGroundControl connects to the SITL on UDP 14550 (and to the drone over USB or a telemetry radio on TELEM1).

## On the drone (Pi 4)
```bash
bash pi/setup_pi.sh                                 # once: OV9281 overlay, UARTs, venv, systemd service
sudo systemctl enable --now pushpak.service         # runs flight.main --clearance aruco --camera real --position aruco
```
