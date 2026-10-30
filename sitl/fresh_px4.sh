#!/usr/bin/env bash
# Fresh PX4 SITL with the Pushpak params (real-drone file + SITL overrides), rebooted so EKF params apply.
# Use a fresh container for every test batch: long-running SITL containers degraded after many
# arm/land cycles (arming refused with "Battery unhealthy", vehicle would not lift).
set -euo pipefail
cd "$(dirname "$0")/.."
PY=${PY:-.venv/bin/python}
sitl/px4.sh stop >/dev/null
sitl/px4.sh start
$PY -m tools.load_params px4/params_pushpak.params | tail -1 || true   # 4 serial-port params do not exist in SITL
$PY -m tools.load_params px4/params_sitl_overrides.params | tail -1
sitl/px4.sh restart
