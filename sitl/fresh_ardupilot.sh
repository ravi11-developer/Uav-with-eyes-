#!/usr/bin/env bash
# Fresh ArduCopter SITL with the Pushpak params (real-drone file + SITL overrides).
# Two load passes with a reboot in between: RNGFND1_* sub-parameters only exist after RNGFND1_TYPE is set
# and the autopilot rebooted. The last reboot makes the EKF source / range finder settings take effect.
# PARAMS_EXTRA=<file.parm>: one more override file loaded last (e.g. ardupilot/params_sitl_extnav.parm: no GPS,
# position from VISION_POSITION_ESTIMATE).
set -euo pipefail
cd "$(dirname "$0")/.."
PY=${PY:-.venv/bin/python}
sitl/ardupilot.sh start >/dev/null
for pass in 1 2; do
  $PY -m tools.load_params ardupilot/params_pushpak.parm >/dev/null || true   # FLOW_* sub-params stay MISSING (SITL: FLOW_TYPE 0)
  $PY -m tools.load_params ardupilot/params_sitl_overrides.parm >/dev/null || true
  [ -n "${PARAMS_EXTRA:-}" ] && { $PY -m tools.load_params "$PARAMS_EXTRA" >/dev/null || true; }
  sitl/ardupilot.sh restart >/dev/null
done
$PY -m tools.load_params "${PARAMS_EXTRA:-ardupilot/params_sitl_overrides.parm}" --check-only | tail -1
echo "ArduCopter SITL ready with Pushpak params"
