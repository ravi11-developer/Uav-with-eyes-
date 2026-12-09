#!/usr/bin/env bash
# A1: headless ArduCopter SITL (built-in physics, X quad) in Docker. No sudo needed.
#   sitl/ardupilot.sh build    -> docker image from sitl/Dockerfile.ardupilot (once, ~20 min)
#   sitl/ardupilot.sh start    -> fresh container "pushpak-ap" on host network (params wiped)
#                                 MAVLink: bridge/scripts tcp 5760 (serial0), QGC udp 14550 (serial1)
#   sitl/ardupilot.sh restart  -> reboot ArduCopter in the same container (keeps loaded params)
#   sitl/ardupilot.sh stop | logs | status
# AP_INSTANCE=N (default 0): an independent SITL copy for parallel runs, container pushpak-ap-N,
#   MAVLink on tcp 5760 + 10*N (ArduPilot's -I instance offset). Instance 0 = the original pushpak-ap on 5760.
set -euo pipefail
cd "$(dirname "$0")/.."
PY=${PY:-.venv/bin/python}
IMAGE=${AP_IMAGE:-pushpak-ardupilot-sitl:4.7.3}
INSTANCE=${AP_INSTANCE:-0}
if [ "$INSTANCE" = 0 ]; then NAME=pushpak-ap; else NAME=pushpak-ap-$INSTANCE; fi
PORT=$((5760 + 10 * INSTANCE))
# Start pose: on the course start line facing north (course x = north). Lat/lon match the bridge's indoor origin.
HOME_POS=${AP_HOME:-17.4457,78.3486,500,0}
wait_ready() { $PY -m sitl.wait_ready --url "tcp:127.0.0.1:$PORT" --timeout "${1:-120}"; }
case "${1:-start}" in
  build)
    docker build -f sitl/Dockerfile.ardupilot -t "$IMAGE" sitl/ ;;
  start)
    docker rm -f "$NAME" >/dev/null 2>&1 || true
    docker run -d --name "$NAME" --network host "$IMAGE" \
      -I "$INSTANCE" --model x --speedup 1 --home "$HOME_POS" --defaults /ap/copter.parm \
      --serial0 tcp:0 --serial1 udpclient:127.0.0.1:14550 >/dev/null
    echo "waiting for ArduCopter (EKF + pre-arm checks)..."
    wait_ready 120 ;;
  restart)
    docker restart "$NAME" >/dev/null
    wait_ready 120 ;;
  stop)
    docker rm -f "$NAME" >/dev/null 2>&1 || true ;;
  logs)
    docker logs --tail 80 "$NAME" ;;
  status)
    docker ps --filter "name=$NAME" ;;
  *)
    echo "usage: $0 build|start|restart|stop|logs|status"; exit 2 ;;
esac
