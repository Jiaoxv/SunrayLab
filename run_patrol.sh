#!/bin/bash
# Run one isolated mission, then independently validate its copied results.
set -eo pipefail
cd "$(dirname "$0")"
case "${1:-dynamic}" in static|dynamic|branch) ;; *) exit 2;; esac
exec 9>"$HOME/sunray-lab/fleet.lock"
flock -n 9 || { echo "A patrol is already running";exit 1; }
python3 - <<'PY'
import socket
for port in (11806,11807,4560):
    with socket.socket() as s:
        if s.connect_ex(('127.0.0.1',port))==0:raise SystemExit('Occupied local port '+str(port))
PY
log=$(mktemp "$HOME/sunray-lab/run-log-XXXXXXXX")
bash fleet.sh "${1:-dynamic}" | tee "$log"
folder=$(head -1 "$log")
test -f "$folder/report.json"
py=$(cat "$HOME/sunray-lab/${folder##*/}/python.path")
python3 -c 'import sys;print(sys.version)'
"$py" audit_fleet.py "$folder"
python3 air_replay.py "$folder/Replay.html" "$folder"
echo "PASS $folder"

