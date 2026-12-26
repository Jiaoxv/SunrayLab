#!/bin/bash
set -eo pipefail
D="$(cd "$(dirname "$0")" && pwd)"
P="$HOME/sunray-lab/px4"
B="$P/build/px4_sitl_default"
T="$P/Tools/simulation/gazebo-classic"
if pgrep -x px4 >/dev/null || pgrep -x gzserver >/dev/null || ss -lun | grep -Eq ':(14540|14580) '; then echo "Simulation ports busy"; exit 1; fi
R=$(mktemp -d /tmp/vla.XXXXXXXX); echo "$R"
cd "$R"
export GAZEBO_MASTER_URI=http://127.0.0.1:11462 GAZEBO_IP=127.0.0.1 GAZEBO_MODEL_DATABASE_URI='' PX4_SIM_MODEL=gazebo-classic_iris
source "$T/setup_gazebo.bash" "$P" "$B"
cleanup(){ if [[ -n "$pid" ]]; then kill "$pid" 2>/dev/null || :; fi; kill "$gz" 2>/dev/null || :; }
trap cleanup EXIT
gzserver --verbose "$T/sitl_gazebo-classic/worlds/empty.world" >gz.log 2>&1 & gz=$!
sleep 3
timeout 15 gz model --spawn-file="$T/sitl_gazebo-classic/models/iris/iris.sdf" --model-name=iris -x 0 -y 0 -z 0.3
"$B/bin/px4" -d "$B/etc" >px4.log 2>&1 & pid=$!
"$HOME/sunray-lab/buildenv/bin/python" -u "$D/flight.py" "$pid" "$D/flight.csv"

python3 "$D/export.py"
