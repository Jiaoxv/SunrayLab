#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
base=$PWD
input=$(realpath "$1")
test -s "$input/report.json"
run=$(mktemp -d "$HOME/sunray-lab/matrix-XXXXXXXX")
out=$base/results/${run##*/}
mkdir "$out"
echo "$out"
cd "$run"
source /opt/ros/noetic/setup.bash
source "$HOME/sunray-lab/trial-SJmvN3qj/ws/devel/setup.bash"
export ROS_MASTER_URI=http://127.0.0.1:11818 ROS_IP=127.0.0.1 ROS_HOME="$run/ros" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for py in "$HOME"/sunray-sim-runs/run-*/env/bin/python;do
 if "$py" -c 'import scipy,numpy' 2>/dev/null;then break;fi
done
echo "$input" > "$out/source.txt"
roslaunch pipe_detection2 lab.launch track_csv:="$run/tracks.csv" > "$out/pcl.log" 2>&1 &
pid=$!
trap 'kill -INT "$pid" 2>/dev/null || :; cp *.csv *.json "$out" 2>/dev/null || :' EXIT
"$py" "$base/core/matrix.py" gas "$input" > "$out/gas.log" &
gas=$!
timeout 200 "$py" "$base/core/matrix.py" pcl "$input" > "$out/replay.log"
wait "$gas"
echo DONE

