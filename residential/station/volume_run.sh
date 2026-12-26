#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
export PYTHONPATH="$HOME/sunray-lab/station-libs:${PYTHONPATH:-}" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for py in "$HOME"/sunray-sim-runs/run-*/env/bin/python;do
 if "$py" -c 'import scipy,numpy,fastapi' 2>/dev/null;then break;fi
done
"$py" -c 'import scipy,numpy,fastapi'
log=$(mktemp "$HOME/sunray-lab/volume-XXXXXXXX")
VOLUME_TRIAL=1 bash blind.sh house_3 710 2>&1 | tee "$log"
d=$(head -1 "$log")
"$py" volume_audit.py "$d" "$d/inspection"
"$py" volume_sweep.py "$d" "$d/inspection"
"$py" volume_summary.py "$d/inspection"
echo "$d/inspection/Index.html"
