#!/bin/bash
# Only the isolated loop.sh SITL harness. All flight logs remain in results/.
set -eo pipefail
cd "$(dirname "$0")"
export PYTHONPATH="$HOME/sunray-lab/station-libs:${PYTHONPATH:-}" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for py in "$HOME"/sunray-sim-runs/run-*/env/bin/python;do
 if "$py" -c 'import scipy,numpy' 2>/dev/null;then break;fi
done
if ! "$py" -c 'import fastapi,uvicorn,websockets';then
 "$py" -m pip install --only-binary=:all: --target "$HOME/sunray-lab/station-libs" -r requirements.txt
fi
session=$(mktemp "$HOME/sunray-lab/loop-session-XXXXXXXX")
bash loop.sh | tee "$session"
folder=$(head -1 "$session")
"$py" loop_finish.py "$folder" "$folder/loop"
"$py" loop_report.py "$folder" "$folder/loop"
echo "$folder/loop/Station.html"
