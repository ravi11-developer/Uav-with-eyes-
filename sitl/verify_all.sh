#!/usr/bin/env bash
# Full software acceptance in ArduCopter SITL: modes 10/15/20 cm x courses (course, landscape) x clearance
# source (fake terrain, vision in the loop). Params loaded once, ArduCopter rebooted before every flight
# (SITL restarts at the home pose with a fresh EKF; params persist). ~60 min.
#   sitl/verify_all.sh            -> reports/verification/{summary.md, *.png, summary.json}
set -uo pipefail
cd "$(dirname "$0")/.."
PY=${PY:-.venv/bin/python}
OUT=reports/verification
mkdir -p "$OUT"
logs=(); rows=()
sitl/fresh_ardupilot.sh >/dev/null 2>&1 || { echo "ArduCopter SITL start failed"; exit 1; }
for course in course landscape; do
  for mode in 20cm 15cm 10cm; do
    for src in fake vision; do
      sitl/ardupilot.sh restart >/dev/null 2>&1 || { rows+=("| $course | $mode | $src | SITL restart failed | | |"); continue; }
      if [ $src = fake ]; then
        out=$($PY -m sitl.run_mission --mode $mode --terrain $course 2>&1 | grep -v '^\[AP\]')
      else
        out=$($PY -m sitl.run_sil --mode $mode --terrain $course --ap --rate 15 2>&1 | grep -v '^\[AP\]')
      fi
      res=$(echo "$out" | sed -n 's/.*result=\(\S*\).*/\1/p')
      log=$(echo "$out" | sed -n 's/.*log=\(\S*\).*/\1/p')
      mn=$(echo "$out" | sed -n 's/.*min \(TRUE \)\?clearance \([0-9.]*\) m.*/\2/p')
      opt=$(echo "$out" | sed -n 's/.*max optimistic \([-+0-9.]*\) m.*/\1/p')
      echo "$course $mode $src: $res min=$mn opt=$opt"
      rows+=("| $course | $mode | $src | ${res:-FAIL} | ${mn:-?} m | ${opt:-–} |")
      [ -n "$log" ] && logs+=("$log")
    done
  done
done
sitl/ardupilot.sh stop >/dev/null
{ echo "# ArduCopter SITL acceptance ($(date '+%Y-%m-%d %H:%M'))"; echo
  echo "ArduCopter 4.7.3 SITL (X quad), Pushpak params, reboot before every flight. min = lowest TRUE clearance in FOLLOW; opt = vision's max optimistic error."; echo
  echo "| course | mode | source | result | min | vision max optimistic |"; echo "|---|---|---|---|---|---|"
  printf '%s\n' "${rows[@]}"; } > "$OUT/summary.md"
[ ${#logs[@]} -gt 0 ] && $PY -m tools.analyze_logs "${logs[@]}" --out "$OUT" > "$OUT/analysis.txt" 2>&1
cat "$OUT/summary.md"
