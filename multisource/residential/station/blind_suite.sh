#!/bin/bash
# Reproduce the three fixed, single-building simulations sequentially.
set -eo pipefail
cd "$(dirname "$0")"
export PYTHONPATH="$HOME/sunray-lab/station-libs:${PYTHONPATH:-}" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
bash station.sh test
for py in "$HOME"/sunray-sim-runs/run-*/env/bin/python;do
 if "$py" -c 'import numpy,scipy,fastapi' 2>/dev/null;then break;fi
done
mkdir -p results
batch=$(mktemp -d "$PWD/results/suite-XXXXXXXX")
folders=()
status=0
for item in house_3:710 house_2:404 house_1:609;do
 file="$batch/${item%:*}.log"
 bash blind_run.sh "${item%:*}" "${item#*:}" 2>&1 | tee "$file" || status=1
 dir="$(head -1 "$file")/inspection"
 if test -s "$dir/check.json";then
   folders+=("$dir")
   "$py" blind_summary.py "$batch" "${folders[@]}"
 else
   echo "Simulation setup or export failed. See $file" >&2
   exit 1
 fi
done
echo "$batch/Review.html"
exit "$status"
