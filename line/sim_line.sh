#!/usr/bin/env bash
# ArduCopter 4.7.3 SITL (Docker, sitl/ardupilot.sh's image) with the REAL drone's parameter file
# line/params_line.parm (+ the SITL hover throttle), then line/line_nav.py --sim with the simulated camera (markers seen from the true pose).
#   line/sim_line.sh --line 200                # any line_nav.py arguments
#   line/sim_line.sh --hover 20
# Watch it in QGroundControl / Mission Planner: UDP 14550.
set -euo pipefail
cd "$(dirname "$0")/.."
PY=${PY:-.venv/bin/python}
NAME=pushpak-ap
IMAGE=${AP_IMAGE:-pushpak-ardupilot-sitl:4.7.3}
URL=tcp:127.0.0.1:5760

wait_port() {                       # until ArduPilot's TCP port accepts connections
  for _ in $(seq 1 60); do (exec 3<>/dev/tcp/127.0.0.1/5760) 2>/dev/null && return 0; sleep 1; done
  echo "SITL did not open port 5760"; exit 1
}
load() {
  $PY -m tools.load_params line/params_line.parm --url $URL >/dev/null || true   # VISO_* MISSING on pass 1
  $PY -m tools.load_params line/params_line_sim.parm --url $URL >/dev/null || true
}

# Start heading = the camera's mount yaw (config/drone.yaml mono_camera.mount_yaw_deg): the CAMERA looks along the
# markers (+x = north), so with the camera at the tail (180) the drone starts facing south.
HDG=$($PY -c "import yaml; print(int(yaml.safe_load(open('config/drone.yaml'))['mono_camera'].get('mount_yaw_deg', 0)) % 360)")

if [ "${KEEP:-0}" != 1 ]; then
  docker rm -f $NAME >/dev/null 2>&1 || true
  docker run -d --name $NAME --network host "$IMAGE" -I 0 --model x --speedup 1 \
    --home 17.4457,78.3486,500,$HDG --defaults /ap/copter.parm \
    --serial0 tcp:0 --serial1 udpclient:127.0.0.1:14550 >/dev/null
  wait_port
  for pass in 1 2; do
    load
    docker restart $NAME >/dev/null
    wait_port
  done
  echo "Parameters not as in the file (expect only BRD_SER1_RTSCTS, which SITL lacks):"
  $PY -m tools.load_params line/params_line.parm --url $URL --check-only | grep -v " OK" || true
else
  docker restart $NAME >/dev/null      # KEEP=1: same parameters, fresh boot
  wait_port
fi
$PY line/line_nav.py --sim --yes "$@"
