#!/bin/bash
# Isolated ROS / PX4 SITL only. The viewer is read-only.
set -eo pipefail
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$HOME/sunray-lab/station-libs:${PYTHONPATH:-}"
for py in "$HOME"/sunray-sim-runs/run-*/env/bin/python; do
 if "$py" -c 'import scipy,numpy' 2>/dev/null;then break;fi
done
"$py" -c 'import scipy,numpy,sys;sys.path.append("/usr/lib/python3/dist-packages");import cv2'
if ! "$py" -c 'import fastapi,websockets,uvicorn' 2>/dev/null; then
 "$py" -m pip install --only-binary=:all: --target "$HOME/sunray-lab/station-libs" -r requirements.txt
fi
case "$1" in
 replay) exec "$py" server.py --run "$2" ;;
 export) exec "$py" server.py --run "$2" --export "$3" ;;
 score) shift; exec "$py" score.py "$@" ;;
 combine) shift; exec "$py" combine.py "$@" ;;
 test) exec "$py" -m unittest -v test_station.py test_phase2.py test_loop.py test_route.py test_patrol.py test_discovery.py test_vertical.py test_chain.py test_cloud.py test_blind.py test_volume.py test_multi.py test_reliability.py ;;
 west|east|north) sides=("$1") ;;
 all) sides=(west north east) ;;
 *) echo 'Usage: bash station.sh west|east|north|all|replay DIR|score DIR|export DIR OUT|combine OUT DIR...|test';exit 2 ;;
esac
shift
folders=()
for side in "${sides[@]}"; do
 "$py" -c 'import socket; s=socket.socket(); s.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1); s.bind(("127.0.0.1",8815))'
 session=$(mktemp "$HOME/sunray-lab/station-log-XXXXXXXX")
 args=("$side" "$@")
 if [[ "$side" = north ]];then args+=(review);fi
 bash fly.sh "${args[@]}" > "$session" &
 flight=$!
 while ! test -s "$session";do kill -0 "$flight" || exit 1;sleep .1;done
 folder=$(head -1 "$session")
 folders+=("$folder")
 echo "$folder"
 echo 'Local monitor  http://127.0.0.1:8815'
 "$py" server.py --run "$folder" &
 station=$!
 trap 'kill -TERM "$station" 2>/dev/null || true' EXIT
 status=0
 wait "$flight" || status=$?
 for tick in {1..100}; do
  if curl -fsS http://127.0.0.1:8815/status 2>/dev/null | grep -q '"done":true'; then break;fi
  sleep .3
 done
 kill -TERM "$station" 2>/dev/null || true
 wait "$station" || true
 trap - EXIT
 cat "$session"
 if [[ $status != 0 ]];then exit "$status";fi
 "$py" score.py "$folder"
 "$py" server.py --run "$folder" --export "$folder/map"
 echo "Replay  $folder/map/Station.html"
done
if [[ ${#folders[@]} -gt 1 ]];then
 "$py" combine.py "$folder/joint" "${folders[@]}"
fi
