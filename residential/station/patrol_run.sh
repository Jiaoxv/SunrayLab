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
bash patrol.sh crossing "$@" >"$session" 2>&1 &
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
"$py" patrol_audit.py "$folder" "$folder/inspection"
"$py" crossing_report.py "$folder" "$folder/inspection"
"$py" patrol_summary.py "$folder/inspection"
"$py" frontier.py "$folder"
echo "$folder/inspection/Station.html"
