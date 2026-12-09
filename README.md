# Pushpak Vimaan: Vision-Based Terrain Clearance (EC4.402 Project 3)

A quadcopter that flies along a straight course of cardboard boxes and keeps a constant **15 cm clearance** above
whatever surface is under it. One **Arducam OV9281** camera on a **Raspberry Pi 4** reads printed **ArUco markers**
on the course; they give the clearance, the drone's position and its heading (no GPS, no mocap, no optical flow).
The flight controller is a Radiolink Pixhawk V3.0 running **ArduCopter 4.7.3** in GUIDED mode.

Full specification: [docs/SPECIFICATION.md](docs/SPECIFICATION.md). To-do list: [docs/next_steps.md](docs/next_steps.md).

## Tests on the drone

| Test | What | Code |
| --- | --- | --- |
| 1 | Hover over the markers | `line/line_nav.py --hover` |
| 2 | Straight line over a flat floor | `line/line_nav.py --line` |
| 3 | Straight line over the boxes, 15 cm above every surface | `flight/main.py --clearance aruco --camera real --position aruco` |

## Folders

| Folder | What |
| --- | --- |
| `line/` | Line demo (tests 1–2): flight script, marker pose, marker map, Pixhawk parameters, SITL script |
| `flight/` | Box-course mission (test 3): MAVLink bridge, controller, mission, marker position |
| `clearance_sources/` | Clearance from the ArUco markers (and a fake terrain for simulation) |
| `perception/` | ArUco detection, camera geometry, calibration, terrain map, height filter |
| `camera/` | OV9281 capture on the Pi (`mono.py`) |
| `sim/` | Simulated camera that sees the markers from the true pose |
| `sitl/` | ArduCopter SITL in Docker and the simulation runs |
| `tools/` | Parameter load/backup, log analysis, ArUco bench viewer, reports |
| `config/` | `drone.yaml` (measured geometry), `modes.yaml`, `markers_course.yaml` |
| `ardupilot/` | ArduCopter parameter files and a backup of the board's parameters |
| `markers/` | Printable ArUco markers and the ChArUco calibration board (PDF) + the script that makes them |
| `pi/` | Pi 4 setup script and systemd service |
| `docs/` | All documentation (below) |
| `reports/` | Simulation results written by the scripts |
| `tests/` | Unit and closed-loop tests |
| `problem-statement/` | Course brief and lab guidelines |

## Docs

- [SPECIFICATION.md](docs/SPECIFICATION.md): what the drone does and how
- [line_run.md](docs/line_run.md): bench and flight steps for tests 1–2
- [test_plan.md](docs/test_plan.md), [checklists.md](docs/checklists.md): hardware test order and pre-flight checklists
- [next_steps.md](docs/next_steps.md): what is left to do
- [aruco_design.md](docs/aruco_design.md): why ArUco markers, camera mount, marker printing and placement
- [wiring.md](docs/wiring.md), [assembly_guide.md](docs/assembly_guide.md), [raspberry_pi.md](docs/raspberry_pi.md): hardware
- [ardupilot_params.md](docs/ardupilot_params.md): why each ArduCopter parameter is set
- [session_report_2026-12-01.md](docs/session_report_2026-12-01.md): last real-drone logs (M2 motor imbalance to fix)
- [technical_report_draft.md](docs/technical_report_draft.md), [method_comparison.md](docs/method_comparison.md): report draft and SITL results

Earlier approaches (stereo camera, MTF-01 optical flow, mocap) were removed from this branch on 2026-12-03;
they are in git history (commit `e2b50b6` and earlier) and on the `mocap_exp` branch.

## Quick start (laptop)

```bash
python -m pytest                                    # unit + closed-loop tests
line/sim_line.sh                                    # line demo in ArduCopter SITL
python -m sitl.run_aruco --mode 10cm --sim          # box-course mission on the Python vehicle model (fast)
sitl/ardupilot.sh build                             # once: ArduCopter 4.7.3 SITL Docker image (~20 min)
sitl/verify_nomocap.sh                              # 12 SITL box-course flights -> reports/nomocap/
```

## On the drone (Pi 4)

```bash
bash pi/setup_pi.sh                                 # once: OV9281 overlay, UARTs, venv, systemd service
python -m perception.calibration mono-capture      # then mono-calibrate -> config/mono_calib.yaml
```

Props stay on the motors: do all bench work with the flight battery unplugged.

Real flight logs (Pixhawk `.bin`) are kept locally in `logs/` (not in git).
