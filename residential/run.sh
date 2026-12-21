#!/bin/bash
# Isolated SITL only. All output folders are unique.
set -eo pipefail
cd "$(dirname "$0")"
case "${1:-dynamic}" in full) args=(dynamic full);; dynamic) args=(dynamic);; clean) args=(clean);; static) args=(static);; *) echo 'Use full, dynamic, clean or static';exit 2;; esac
mkdir -p results
session=$(mktemp "$HOME/sunray-lab/wall-run-XXXXXXXX")
bash fly.sh "${args[@]}" | tee "$session"
out=$(head -1 "$session")
test -s "$out/gas_report.json"
for py in "$HOME"/sunray-sim-runs/run-*/env/bin/python;do
 if "$py" -c 'import scipy,numpy' 2>/dev/null;then break;fi
done
"$py" audit.py "$out"
"$py" replay.py "$out/Review.html" "$out"
echo "PASS $out"

