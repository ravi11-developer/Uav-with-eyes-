#!/usr/bin/env bash
# A1: headless PX4 SITL (Gazebo Classic, iris) in Docker. No sudo needed.
#   sitl/px4.sh start   -> container "pushpak-px4" on host network
#                          MAVLink: offboard API udp 14540, GCS udp 14550
#   sitl/px4.sh restart -> reboot PX4 in the same container (keeps loaded params)
#   sitl/px4.sh stop | logs | status
#   PX4_GUI=1 sitl/px4.sh start  -> also lets `docker exec pushpak-px4 gzclient` open Gazebo's 3D window
set -euo pipefail
IMAGE=${PX4_IMAGE:-jonasvautherin/px4-gazebo-headless:1.14.3}
NAME=pushpak-px4
case "${1:-start}" in
  start)
    docker rm -f "$NAME" >/dev/null 2>&1 || true
    # Both MAVLink targets (QGC 14550, API 14540) -> this machine. Without args the image
    # sends to the default gateway, which on --network host is the LAN router.
    GUI_ARGS=()
    if [ "${PX4_GUI:-0}" = 1 ] && [ -n "${DISPLAY:-}" ]; then
      # Share the desktop's X socket + auth cookie so `gzclient` (Gazebo's 3D window) can run in the container.
      GUI_ARGS=(-v /tmp/.X11-unix:/tmp/.X11-unix:ro -e DISPLAY="$DISPLAY" -e QT_X11_NO_MITSHM=1)
      [ -n "${XAUTHORITY:-}" ] && GUI_ARGS+=(-v "$XAUTHORITY":/tmp/.xauth:ro -e XAUTHORITY=/tmp/.xauth)
    fi
    docker run -dit --name "$NAME" --network host "${GUI_ARGS[@]}" "$IMAGE" 127.0.0.1 127.0.0.1 >/dev/null
    echo "waiting for PX4 to be ready..."
    for _ in $(seq 1 120); do
      if docker logs "$NAME" 2>&1 | grep -aq "home set"; then echo "PX4 ready"; exit 0; fi
      sleep 1
    done
    echo "PX4 did not report ready in 120 s"; docker logs --tail 40 "$NAME"; exit 1 ;;
  restart)
    docker restart "$NAME" >/dev/null
    since=$(date +%s)
    for _ in $(seq 1 120); do
      if docker logs --since "$since" "$NAME" 2>&1 | grep -aq "home set"; then echo "PX4 ready"; exit 0; fi
      sleep 1
    done
    echo "PX4 did not report ready in 120 s"; exit 1 ;;
  stop)   docker rm -f "$NAME" >/dev/null 2>&1 || true; echo stopped ;;
  logs)   docker logs "$NAME" 2>&1 | tr "\r" "\n" | grep -av "pxh>" | tail -n "${2:-50}" ;;
  status) docker ps --filter "name=$NAME" --format '{{.Status}}' ;;
  *) echo "usage: $0 start|stop|logs|status"; exit 2 ;;
esac
