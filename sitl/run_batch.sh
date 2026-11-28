#!/usr/bin/env bash
# A4 acceptance run: full fake course in ArduCopter SITL for each mode (reboot before every flight),
# then the analyser over the new logs.   Usage: sitl/run_batch.sh [20cm 15cm 10cm]
set -uo pipefail
cd "$(dirname "$0")/.."
PY=${PY:-.venv/bin/python}
MODES=${*:-20cm 15cm 10cm}
logs=()
fail=0
sitl/fresh_ardupilot.sh >/dev/null 2>&1 || { echo "ArduCopter SITL start failed"; exit 1; }
for m in $MODES; do
  echo "== $m: ArduCopter reboot"
  sitl/ardupilot.sh restart >/dev/null 2>&1 || { echo "SITL restart failed"; fail=1; continue; }
  out=$($PY -m sitl.run_mission --mode "$m" 2>&1 | grep -v '^\[AP\]')
  echo "$out" | tail -3
  log=$(echo "$out" | sed -n 's/.*log=\(\S*\).*/\1/p')
  [ -n "$log" ] && logs+=("$log") || fail=1
done
sitl/ardupilot.sh stop >/dev/null
[ ${#logs[@]} -gt 0 ] && $PY -m tools.analyze_logs "${logs[@]}" --out reports/sitl
exit $fail
