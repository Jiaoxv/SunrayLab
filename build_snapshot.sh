#!/bin/bash
set -e
cd "$(dirname "$0")"
base="$PWD"
out=$(mktemp -d "$HOME/sunray-lab/buildsrc-XXXXXXXX")
report="$base/inspect/$(basename "$out")"
mkdir -p "$report"
cp compile.sh deps.sh fix_livox_plugin.py "$out/"
bash -n "$out/compile.sh"
bash -n "$out/deps.sh"
sudo -v
trial=''
if [[ ! -d results ]] || ! find results -name 'trial.log' -print -quit | grep -q .; then
    bash start.sh > "$report/trial-start.log" 2>&1 &
    trial=$!
fi
cd "$out"
rc=0
bash compile.sh "$report" "$1" || rc=1
if [[ -n "$trial" ]]; then wait "$trial" || rc=1;fi
echo "Build finished: $rc"
exit "$rc"
