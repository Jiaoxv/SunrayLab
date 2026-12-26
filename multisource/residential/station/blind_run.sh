#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
export PYTHONPATH="$HOME/sunray-lab/station-libs:${PYTHONPATH:-}" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for py in "$HOME"/sunray-sim-runs/run-*/env/bin/python;do
 if "$py" -c 'import scipy,numpy,fastapi' 2>/dev/null;then break;fi
done
"$py" -c 'import scipy,numpy,fastapi'
log=$(mktemp "$HOME/sunray-lab/blind-XXXXXXXX")
status=0
bash blind.sh "${1:-house_3}" "${2:-710}" 2>&1 | tee "$log" || status=$?
d=$(head -1 "$log")
test -s "$d/reference.csv" || exit 1
"$py" blind_audit.py "$d" "$d/inspection"
if "$py" -c 'import json,sys;sys.exit(0 if json.load(open(sys.argv[1]))["passed"] else 1)' "$d/inspection/check.json";then
 "$py" tracer_trial.py "$d/inspection"
fi
"$py" blind_report.py "$d/inspection" "$d/inspection"
echo "$d/inspection/Review.html"
if [ "$status" != 0 ];then exit "$status";fi
"$py" -c 'import json,sys;sys.exit(0 if json.load(open(sys.argv[1]))["passed"] else 2)' "$d/inspection/check.json"
