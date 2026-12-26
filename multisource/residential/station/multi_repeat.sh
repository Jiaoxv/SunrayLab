#!/bin/bash
# Repeated frozen acceptance matrix: each scenario run REPS times (default 3).
# Scenario definitions are identical to multi_suite.sh (frozen, unchanged).
# Keeps every success and failure; never filters or retries to pick a winner.
set -eo pipefail
cd "$(dirname "$0")"
export PYTHONPATH="$HOME/sunray-lab/station-libs:${PYTHONPATH:-}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for py in "$HOME"/sunray-sim-runs/run-*/env/bin/python;do
 if "$py" -c 'import scipy,numpy,fastapi' 2>/dev/null;then break;fi
done
out=${1:-"$PWD/p0-repeat"}
reps=${2:-3}
mkdir -p "$out"
run_one(){
 local name=$1 wind=$2 sources=$3 tag=$4 log
 log="$out/$tag.log"
 echo "SCENARIO $name rep=$tag wind_x=$wind sources=${sources:-<none>}"
 if [[ "$sources" == default ]];then
  MULTI_AUDIT_ONLY=1 TRACER_CROSSWIND="$wind" bash multi_run.sh > "$log" 2>&1
 else
  MULTI_AUDIT_ONLY=1 TRACER_CROSSWIND="$wind" TRACER_SOURCES="$sources" bash multi_run.sh > "$log" 2>&1
 fi
 local d
 d=$(head -1 "$log")
 printf '%s\n' "$d" > "$out/$tag.path"
 cp "$log" "$d/inspection/scenario.log"
}
for r in $(seq 1 "$reps");do
 run_one zero .15 '' "zero__rep$r"
 run_one neighbor .15 'rise0_0:.44,rise0_1:.49' "neighbor__rep$r"
 run_one crosswind_neg -.35 default "crosswind_neg__rep$r"
 run_one crosswind_pos .35 default "crosswind_pos__rep$r"
done
"$py" repeat_summary.py "$out"