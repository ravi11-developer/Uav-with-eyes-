#!/usr/bin/env bash
# The 12-flight method batch (2 courses x 20/15/10 cm x 2 seeds) on several ArduCopter SITL instances at once.
# Each worker owns one instance (AP_INSTANCE, tcp 5760+10*N): fresh params once, then reboot before every flight.
#   POSITION=mocap  PARAMS=ardupilot/params_sitl_mocap.parm  OUT=reports/mocap   sitl/verify_parallel.sh
#   POSITION=aruco  PARAMS=ardupilot/params_sitl_extnav.parm OUT=reports/nomocap EXTRA=--tfluna sitl/verify_parallel.sh
# WORKERS (default 4), FIRST_INSTANCE (default 1: instance 0 stays free for interactive use).
# Same output as sitl/verify_{mocap,nomocap}.sh: OUT/{summary.jsonl, summary.md, aggregate.json, *.png}.
set -uo pipefail
cd "$(dirname "$0")/.."
PY=${PY:-.venv/bin/python}
POSITION=${POSITION:-mocap}
PARAMS=${PARAMS:-ardupilot/params_sitl_mocap.parm}
OUT=${OUT:-reports/$POSITION}
EXTRA=${EXTRA:-}
WORKERS=${WORKERS:-4}
FIRST=${FIRST_INSTANCE:-1}
mkdir -p "$OUT/parts"
rm -f "$OUT"/parts/*.jsonl "$OUT"/parts/*.log
jobs=()
for course in course landscape; do for mode in 20cm 15cm 10cm; do for seed in 1 2; do
  jobs+=("$course $mode $seed")
done; done; done

worker() {
  local w=$1 inst=$((FIRST + $1)) port=$((5760 + 10 * (FIRST + $1)))
  local part="$OUT/parts/w$w.jsonl" log="$OUT/parts/w$w.log"
  AP_INSTANCE=$inst PARAMS_EXTRA=$PARAMS sitl/fresh_ardupilot.sh >>"$log" 2>&1 || { echo "worker $w: SITL start failed" >>"$log"; }
  for ((j = w; j < ${#jobs[@]}; j += WORKERS)); do
    read -r course mode seed <<<"${jobs[$j]}"
    if ! AP_INSTANCE=$inst sitl/ardupilot.sh restart >>"$log" 2>&1; then
      echo "{\"terrain\": \"$course\", \"mode\": \"$mode\", \"seed\": $seed, \"position\": \"$POSITION\", \"result\": \"SITL_RESTART_FAILED\"}" >>"$part"
      continue
    fi
    out=$($PY -m sitl.run_aruco --mode "$mode" --terrain "$course" --position "$POSITION" --seed "$seed" \
          --url "tcp:127.0.0.1:$port" $EXTRA 2>&1)
    line=$(echo "$out" | sed -n 's/^SUMMARY //p')
    [ -z "$line" ] && line="{\"terrain\": \"$course\", \"mode\": \"$mode\", \"seed\": $seed, \"position\": \"$POSITION\", \"result\": \"CRASH\"}"
    echo "$line" >>"$part"
    echo "w$w $course $mode s$seed: $(echo "$out" | grep -E '^result=|^FOLLOW' | sed 's/ log=.*//' | tr '\n' ' ')" | tee -a "$log"
  done
  AP_INSTANCE=$inst sitl/ardupilot.sh stop >/dev/null 2>&1
}

for ((w = 0; w < WORKERS; w++)); do worker "$w" & done
wait
# merge in the fixed job order (course, mode, seed)
$PY - "$OUT" <<'PY'
import json, sys, pathlib
out = pathlib.Path(sys.argv[1])
runs = [json.loads(l) for p in sorted((out / "parts").glob("w*.jsonl")) for l in p.read_text().splitlines() if l.strip()]
order = {(c, m, s): i for i, (c, m, s) in enumerate((c, m, s) for c in ("course", "landscape")
                                                   for m in ("20cm", "15cm", "10cm") for s in (1, 2))}
runs.sort(key=lambda r: order.get((r.get("terrain"), r.get("mode"), r.get("seed")), 99))
(out / "summary.jsonl").write_text("".join(json.dumps(r) + "\n" for r in runs))
PY
$PY -m tools.method_report "$OUT/summary.jsonl" --out "$OUT" > "$OUT/summary.md"
cat "$OUT/summary.md"
