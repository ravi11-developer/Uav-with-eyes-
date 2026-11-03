#!/usr/bin/env bash
# Live demo on this desktop: PX4 SITL + Gazebo 3D window + the vision pipeline view, flown by vision.
#   sitl/live_demo.sh [10cm|15cm|20cm] [landscape|course]
# Opens: Gazebo (gzclient: the PX4 iris over the cardboard course) and Chrome at
# http://127.0.0.1:8765/ (left camera, SGBM disparity, side view, live clearance numbers).
set -euo pipefail
cd "$(dirname "$0")/.."
MODE=${1:-10cm}
COURSE=${2:-landscape}
PY=${PY:-.venv/bin/python}
PORT=${PORT:-8765}   # live view port; set PORT=... if 8765 is taken
export PX4_GUI=1
echo "1/5 fresh PX4 SITL with params"
sitl/fresh_px4.sh
echo "2/5 Gazebo 3D window"
docker exec -d -e LIBGL_ALWAYS_SOFTWARE=1 pushpak-px4 bash -c "source /usr/share/gazebo/setup.sh; \
  export GAZEBO_MODEL_PATH=\$GAZEBO_MODEL_PATH:/root/Firmware/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models; \
  export GAZEBO_PLUGIN_PATH=\$GAZEBO_PLUGIN_PATH:/root/Firmware/build/px4_sitl_default/build_gazebo-classic; \
  export GAZEBO_MODEL_DATABASE_URI=''; gzclient > /tmp/gzclient.log 2>&1"
echo "3/5 course boxes into the Gazebo world"
$PY -m sitl.gazebo_course --course "$COURSE"
echo "4/5 live pipeline view in Chrome (http://127.0.0.1:$PORT/)"
( sleep 4; setsid google-chrome --new-window http://127.0.0.1:$PORT/ >/dev/null 2>&1 & )
echo "5/5 fly: $MODE mode, vision in the loop (take-off in ${WAIT_S:-15} s)"
$PY -m tools.demo_video --px4 --live --port "$PORT" --wait-s "${WAIT_S:-15}" --mode "$MODE" --terrain "$COURSE" --out "reports/demo/live_${MODE}_${COURSE}_$(date +%H%M%S).mp4"
echo "done. Gazebo stays open; stop everything with: sitl/px4.sh stop"
