#!/bin/bash
# Ablation harness: run one independent scenario under four mechanism configs.
#   baseline     : SHAPE_VETO=0 WEAK_REVISIT=0  (original behaviour)
#   veto_only    : SHAPE_VETO=1 WEAK_REVISIT=0
#   revisit_only : SHAPE_VETO=0 WEAK_REVISIT=1
#   full         : SHAPE_VETO=1 WEAK_REVISIT=1  (delivered)
# Usage: bash ablation.sh <out_dir> <wind> <sources>
set -eo pipefail
cd "$(dirname "$0")"
export PYTHONPATH="$HOME/sunray-lab/station-libs:${PYTHONPATH:-}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for py in "$HOME"/sunray-sim-runs/run-*/env/bin/python;do
 if "$py" -c 'import scipy,numpy,fastapi' 2>/dev/null;then break;fi
done
out=$1; wind=$2; sources=$3
mkdir -p "$out"
run_cfg(){
 local cfg=$1 sv=$2 wr=$3 log
 log="$out/$cfg.log"
 echo "ABLATION $cfg wind_x=$wind sources=$sources"
 MR_SHAPE_VETO=$sv MR_WEAK_REVISIT=$wr MULTI_AUDIT_ONLY=1 TRACER_CROSSWIND="$wind" TRACER_SOURCES="$sources" bash multi_run.sh > "$log" 2>&1
 local d
 d=$(head -1 "$log")
 printf '%s\n' "$d" > "$out/$cfg.path"
 cp "$log" "$d/inspection/scenario.log"
}
run_cfg baseline 0 0
run_cfg veto_only 1 0
run_cfg revisit_only 0 1
run_cfg full 1 1
"$py" dev_summary.py "$out"