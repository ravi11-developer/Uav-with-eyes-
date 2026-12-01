#!/usr/bin/env bash
# Live demo on this desktop: ArduCopter SITL flown by the vision pipeline, with the pipeline view.
# STEREO METHOD, KEPT AS HISTORY (2026-12-01): the drone now uses one OV9281 + ArUco markers (README.md).
#   sitl/live_demo.sh [10cm|15cm|20cm] [landscape|course]
# Opens Chrome at http://127.0.0.1:8765/ (left camera, SGBM disparity, side view with the drone over the
# course, live clearance numbers). QGroundControl on UDP 14550 shows the vehicle (GUIDED, altitude, attitude).
# (The PX4 version also opened a Gazebo Classic 3D window; ArduPilot SITL here uses its built-in physics.)
set -euo pipefail
cd "$(dirname "$0")/.."
MODE=${1:-10cm}
COURSE=${2:-landscape}
PY=${PY:-.venv/bin/python}
PORT=${PORT:-8765}   # live view port; set PORT=... if 8765 is taken
echo "1/3 fresh ArduCopter SITL with params"
sitl/fresh_ardupilot.sh
echo "2/3 live pipeline view in Chrome (http://127.0.0.1:$PORT/)"
( sleep 4; setsid google-chrome --new-window http://127.0.0.1:$PORT/ >/dev/null 2>&1 & )
echo "3/3 fly: $MODE mode, vision in the loop (take-off in ${WAIT_S:-15} s)"
$PY -m tools.demo_video --ap --live --port "$PORT" --wait-s "${WAIT_S:-15}" --mode "$MODE" --terrain "$COURSE" --out "reports/demo/live_${MODE}_${COURSE}_$(date +%H%M%S).mp4"
echo "done. Stop the simulator with: sitl/ardupilot.sh stop"
