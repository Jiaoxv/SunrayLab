#!/bin/bash
# Independent development scenarios for multi-source search tuning.
# Uses risers NOT present in the frozen acceptance matrix (rise2_*/rise3_*),
# and does not touch the frozen coordinates, wind or source counts.
# Covers: zero-source, single, adjacent double, wide/independent double,
# weak signal, and both crosswind signs. Sequential isolated PX4 SITL only.
set -eo pipefail
cd "$(dirname "$0")"
export PYTHONPATH="$HOME/sunray-lab/station-libs:${PYTHONPATH:-}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for py in "$HOME"/sunray-sim-runs/run-*/env/bin/python;do
 if "$py" -c 'import scipy,numpy,fastapi' 2>/dev/null;then break;fi
done
out=${1:-"$PWD/dev-suite"}
mkdir -p "$out"
run_scenario(){
 local name=$1 wind=$2 sources=$3 log
 log="$out/$name.log"
 echo "DEV SCENARIO $name wind_x=$wind sources=${sources:-<none>}"
 if [[ -z "$sources" ]];then
  MULTI_AUDIT_ONLY=1 TRACER_CROSSWIND="$wind" TRACER_SOURCES='' bash multi_run.sh > "$log" 2>&1
 else
  MULTI_AUDIT_ONLY=1 TRACER_CROSSWIND="$wind" TRACER_SOURCES="$sources" bash multi_run.sh > "$log" 2>&1
 fi
 local d
 d=$(head -1 "$log")
 printf '%s\n' "$d" > "$out/$name.path"
 cp "$log" "$d/inspection/scenario.log"
 "$py" dev_summary.py "$out"
}
run_scenario dev_zero .2 ''
run_scenario dev_single .2 'rise2_1:.45'
run_scenario dev_east_adj -.3 'rise2_1:.4,rise2_2:.45'
run_scenario dev_east_pair .3 'rise2_0:.35,rise2_3:.5'
run_scenario dev_south_adj .25 'rise3_1:.42,rise3_2:.46'
run_scenario dev_south_weak -.3 'rise3_0:.3,rise3_3:.5'
run_scenario dev_east_cross_neg -.35 'rise2_0:.44,rise2_2:.49'
run_scenario dev_east_cross_pos .35 'rise2_0:.44,rise2_2:.49'