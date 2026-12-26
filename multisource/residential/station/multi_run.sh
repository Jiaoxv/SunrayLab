#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
export PYTHONPATH="$HOME/sunray-lab/station-libs:${PYTHONPATH:-}" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for py in "$HOME"/sunray-sim-runs/run-*/env/bin/python;do
 if "$py" -c 'import scipy,numpy,fastapi' 2>/dev/null;then break;fi
done
export py
if [[ "$1" == replay ]];then
 d=${2:-../../Next/multi2}
 if ! test -s "$d/Station.html";then d=/mnt/c/Users/111/Documents/Codex/2026-12-19/new-chat/outputs/Next/multi2;fi
 exec "$py" station_local.py "$d"
fi
log=$(mktemp "$HOME/sunray-lab/dual-XXXXXXXX")
MULTI_TRIAL=1 TRACER_CROSSWIND="${TRACER_CROSSWIND-.15}" TRACER_WIND_Y="${TRACER_WIND_Y-1}" VOLUME_TRIAL=1 bash blind.sh house_3 710 > "$log" 2>&1 &
flight=$!
until test -s "$log";do kill -0 "$flight" || exit 1;sleep .2;done
d=$(head -1 "$log")
echo "$d"
echo "http://127.0.0.1:8826"
"$py" server.py --run "$d" --port 8826 &
server=$!
trap 'kill -TERM "$server" 2>/dev/null || true' EXIT
wait "$flight"
if [[ "${MULTI_AUDIT_ONLY:-0}" == 1 ]];then
 "$py" multi_audit.py "$d" "$d/inspection"
else
 bash multi_export.sh "$d" "$d/inspection"
fi
echo "$d/inspection/Station.html"
