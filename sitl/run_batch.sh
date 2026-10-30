#!/usr/bin/env bash
# A4 acceptance run: full fake course in PX4 SITL for each mode, fresh container per run,
# then the analyser over the new logs.   Usage: sitl/run_batch.sh [20cm 15cm 10cm]
set -uo pipefail
cd "$(dirname "$0")/.."
PY=${PY:-.venv/bin/python}
MODES=${*:-20cm 15cm 10cm}
logs=()
fail=0
for m in $MODES; do
  echo "== $m: fresh PX4"
  sitl/fresh_px4.sh >/dev/null 2>&1 || { echo "PX4 start failed"; fail=1; continue; }
  out=$($PY -m sitl.run_mission --mode "$m" 2>&1 | grep -v '^\[PX4\]')
  echo "$out" | tail -3
  log=$(echo "$out" | sed -n 's/.*log=\(\S*\).*/\1/p')
  [ -n "$log" ] && logs+=("$log") || fail=1
done
sitl/px4.sh stop >/dev/null
[ ${#logs[@]} -gt 0 ] && $PY -m tools.analyze_logs "${logs[@]}" --out reports/sitl
exit $fail
