#!/usr/bin/env bash
# Full software acceptance in PX4 SITL: modes 10/15/20 cm x courses (course, landscape) x clearance
# source (fake terrain, vision in the loop). Fresh container per flight. ~30 min.
#   sitl/verify_all.sh            -> reports/verification/{summary.md, *.png, summary.json}
set -uo pipefail
cd "$(dirname "$0")/.."
PY=${PY:-.venv/bin/python}
OUT=reports/verification
mkdir -p "$OUT"
logs=(); rows=()
for course in course landscape; do
  for mode in 20cm 15cm 10cm; do
    for src in fake vision; do
      sitl/fresh_px4.sh >/dev/null 2>&1 || { rows+=("| $course | $mode | $src | PX4 start failed | | |"); continue; }
      if [ $src = fake ]; then
        out=$($PY -m sitl.run_mission --mode $mode --terrain $course 2>&1 | grep -v '^\[PX4\]')
      else
        out=$($PY -m sitl.run_sil --mode $mode --terrain $course --px4 --rate 15 2>&1 | grep -v '^\[PX4\]')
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
sitl/px4.sh stop >/dev/null
{ echo "# PX4 SITL acceptance ($(date '+%Y-%m-%d %H:%M'))"; echo
  echo "Fresh PX4 v1.14.3 container per flight. min = lowest TRUE clearance in FOLLOW; opt = vision's max optimistic error."; echo
  echo "| course | mode | source | result | min | vision max optimistic |"; echo "|---|---|---|---|---|---|"
  printf '%s\n' "${rows[@]}"; } > "$OUT/summary.md"
[ ${#logs[@]} -gt 0 ] && $PY -m tools.analyze_logs "${logs[@]}" --out "$OUT" > "$OUT/analysis.txt" 2>&1
cat "$OUT/summary.md"
