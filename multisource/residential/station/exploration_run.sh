#!/bin/bash
# Simulation only. Keep the flight and station in one foreground session.
set -eo pipefail
cd "$(dirname "$0")"
export PYTHONPATH="$HOME/sunray-lab/station-libs:${PYTHONPATH:-}" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for py in "$HOME"/sunray-sim-runs/run-*/env/bin/python;do
 if "$py" -c 'import scipy,numpy' 2>/dev/null;then break;fi
done
if ! "$py" -c 'import fastapi,uvicorn,websockets';then
 "$py" -m pip install --only-binary=:all: --target "$HOME/sunray-lab/station-libs" -r requirements.txt
fi
"$py" -c 'import socket; s=socket.socket(); s.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1); s.bind(("127.0.0.1",8815))'
session=$(mktemp "$HOME/sunray-lab/integrated-XXXXXXXX")
bash exploration.sh crossing calibrated "$@" >"$session" 2>&1 &
pid=$!
while ! test -s "$session";do kill -0 "$pid" || exit 1;sleep .1;done
folder=$(head -1 "$session")
test -d "$folder"
echo '{"mode":"adaptive"}' > "$folder/mission.json"
echo "$folder"
echo "http://127.0.0.1:8815/"
"$py" -u adaptive_server.py "$folder" "$folder/inspection" &
svc=$!
trap 'kill -TERM "$svc" 2>/dev/null || true' EXIT
status=0
wait "$pid" || status=$?
cat "$session"
test "$status" = 0 || exit "$status"
wait "$svc"
trap - EXIT
test -s "$folder/inspection/Station.html"
"$py" exploration_audit.py "$folder" "$folder/inspection"
"$py" crossing_report.py "$folder" "$folder/inspection"
"$py" patrol_summary.py "$folder/inspection"
"$py" exploration_report.py "$folder/inspection"
echo "$folder/inspection/Station.html"
if [[ " $* " == *" vertical "* ]];then
 "$py" vertical_audit.py "$folder" "$folder/inspection"
 echo "$folder/inspection/Coverage.html"
fi
if [[ " $* " == *" chain "* ]];then
 "$py" chain_audit.py "$folder" "$folder/inspection"
fi
if [[ " $* " == *" cloud "* ]];then
 "$py" cloud_audit.py "$folder" "$folder/inspection"
 "$py" graph_slam.py "$folder" "$folder/inspection/graph"
 "$py" graph_check.py "$folder" "$folder/inspection/graph"
 "$py" graph_export.py "$folder" "$folder/inspection/graph"
 "$py" gust_trials.py "$folder" "$folder/inspection/gust_trials.json"
 "$py" nav_trials.py "$folder/inspection/nav_trials.json"
fi
if [[ " $* " == *" cloud "* ]];then
 "$py" detour_replay.py "$folder" "$folder/inspection/detours.json"
 "$py" cloud_report.py "$folder/inspection"
 echo "$folder/inspection/Review.html"
fi
