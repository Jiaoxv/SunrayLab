#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
base=$PWD
work=$(mktemp -d "$HOME/sunray-lab/resume-XXXXXXXX")
out="$base/inspect/$(basename "$work")"
mkdir -p "$out"
cp restore_sim.sh vendor.sh rig.py "$work/"
cp results/trial-SJmvN3qj/static/scanned.world "$work/"
cd "$work"
for f in *.sh;do bash -n "$f";done
exec > >(tee "$out/progress.log") 2>&1
echo "Checking ROS and PX4 simulation in $out"
(
    rc=0; bash restore_sim.sh "$out" > "$out/px4.log" 2>&1 || rc=$?
    echo "PX4=$rc" | tee "$out/px4.status"; tail -12 "$out/px4.log"
) &
p=$!
s=0
bash vendor.sh "$out" > "$out/vendor.log" 2>&1 || s=$?
echo "VENDOR_RIG=$s" | tee "$out/vendor.status"
tail -15 "$out/vendor.log"
while [[ ! -e "$out/px4.status" ]] && kill -0 "$p" 2>/dev/null; do
    files=("$out"/px4.log "$out"/attempt*.log)
    tail -1 "${files[-1]}" 2>/dev/null | cut -c1-150 || true
    sleep 12
done
wait "$p"
test "$s" = 0 && grep -q '^PX4=0$' "$out/px4.status" || exit 1
