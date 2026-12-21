#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
base=$PWD
work=$(mktemp -d "$HOME/sunray-lab/verify-XXXXXXXX")
out="$base/inspect/$(basename "$work")"
mkdir -p "$out"
cp px_repair.sh vendor.sh rig.py "$work/"
cp results/trial-SJmvN3qj/static/scanned.world "$work/"
cd "$work"
for f in *.sh;do bash -n "$f";done
exec > >(tee "$out/progress.log") 2>&1
echo "Verifying simulation only"
(
    rc=0; bash px_repair.sh "$out" > "$out/px4.log" 2>&1 || rc=$?
    echo "PX4=$rc" | tee "$out/px4.status"; tail -12 "$out/px4.log"
) &
p=$!
s=0
bash vendor.sh "$out" > "$out/vendor.log" 2>&1 || s=$?
echo "VENDOR_RIG=$s" | tee "$out/vendor.status"
tail -15 "$out/vendor.log"
wait "$p"
echo 'Done. Read both status files.'
