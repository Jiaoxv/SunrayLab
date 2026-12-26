#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
export PYTHONPATH="$HOME/sunray-lab/station-libs:${PYTHONPATH:-}" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for py in "$HOME"/sunray-sim-runs/run-*/env/bin/python; do
 if "$py" -c 'import scipy,numpy,fastapi' 2>/dev/null;then exec "$py" export_vla.py;fi
done
exit 1
