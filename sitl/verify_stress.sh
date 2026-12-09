#!/usr/bin/env bash
# Stress scenarios for a position method, 10 cm mode on the full course, 2 seeds each, on parallel SITL instances:
#   harsh_camera     1 px corner noise, 20 % missed detections, 100 ms camera delay (VISO_DELAY_MS stays 50)
#   no_markers_gap   no readable markers 2.3-2.7 m: the floor just before the 15 cm box
#   no_markers_box   no readable markers 3.7-4.0 m: most of the 20 cm box top
#   POSITION=aruco PARAMS=ardupilot/params_sitl_extnav.parm OUT=reports/stress_nomocap FIRST_INSTANCE=7 sitl/verify_stress.sh
#   POSITION=mocap PARAMS=ardupilot/params_sitl_mocap.parm  OUT=reports/stress_mocap   FIRST_INSTANCE=1 sitl/verify_stress.sh
set -uo pipefail
cd "$(dirname "$0")/.."
PY=${PY:-.venv/bin/python}
POSITION=${POSITION:-mocap}
PARAMS=${PARAMS:-ardupilot/params_sitl_mocap.parm}
OUT=${OUT:-reports/stress_$POSITION}
WORKERS=${WORKERS:-6}
FIRST=${FIRST_INSTANCE:-1}
mkdir -p "$OUT/parts"
rm -f "$OUT"/parts/*
jobs=()
for seed in 1 2; do
  jobs+=("harsh_camera|$seed|--pixel-noise 1.0 --miss-rate 0.2 --latency 0.1")
  jobs+=("no_markers_gap|$seed|--drop-markers 2.3:2.7")
  jobs+=("no_markers_box|$seed|--drop-markers 3.7:4.0")
done
worker() {
  local w=$1 inst=$((FIRST + $1)) port=$((5760 + 10 * (FIRST + $1)))
  local part="$OUT/parts/w$w.jsonl" log="$OUT/parts/w$w.log"
  AP_INSTANCE=$inst PARAMS_EXTRA=$PARAMS sitl/fresh_ardupilot.sh >>"$log" 2>&1
  for ((j = w; j < ${#jobs[@]}; j += WORKERS)); do
    IFS='|' read -r label seed args <<<"${jobs[$j]}"
    AP_INSTANCE=$inst sitl/ardupilot.sh restart >>"$log" 2>&1
    out=$($PY -m sitl.run_aruco --mode 10cm --terrain course --position "$POSITION" --seed "$seed" --label "$label" \
          --url "tcp:127.0.0.1:$port" $args 2>&1)
    line=$(echo "$out" | sed -n 's/^SUMMARY //p')
    [ -z "$line" ] && line="{\"label\": \"$label\", \"seed\": $seed, \"position\": \"$POSITION\", \"mode\": \"10cm\", \"terrain\": \"course\", \"result\": \"CRASH\"}"
    echo "$line" >>"$part"
    echo "w$w $label s$seed: $(echo "$out" | grep -E '^result=|^FOLLOW|->' | sed 's/ log=.*//' | tr '\n' ' ')" | tee -a "$log"
  done
  AP_INSTANCE=$inst sitl/ardupilot.sh stop >/dev/null 2>&1
}
for ((w = 0; w < WORKERS; w++)); do worker "$w" & done
wait
cat "$OUT"/parts/w*.jsonl > "$OUT/summary.jsonl"
echo "stress batch done: $OUT/summary.jsonl"
# The 1 m gap scenario (no_markers_long, --drop-markers 2.2:3.2, 2 seeds) was run separately with the same
# settings and appended to summary.jsonl (2026-12-01).
