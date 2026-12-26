#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
base=$PWD
lab=$HOME/sunray-lab
px=$lab/px4
build=$px/build/px4_sitl_default
plugin=$build/build_gazebo-classic/libgazebo_mavlink_interface.so
run=$(mktemp -d "$lab/fleet-XXXXXXXX")
out=$base/results/${run##*/}
mkdir -p "$out" "$run/instance"
echo "$out"
export MAP=${MAP:-$lab/maps-gGXWModN}
cp *.py residential.world layout.json "$run/"
cd "$run"
python3 - <<'END'
import xml.etree.ElementTree as E
t=E.parse("residential.world")
E.SubElement(t.find("world"),"model",name="patrol")
t.write("scanned.world")
END
source /opt/ros/noetic/setup.bash
source "$lab/ros_build/devel/setup.bash"
export MODEL_ROOT=$lab/Sunray/Simulation/sunray_simulator/models
export GAZEBO_PLUGIN_PATH="$lab/ros_build/devel/lib:$(dirname "$plugin"):/opt/ros/noetic/lib"
export LD_LIBRARY_PATH="/usr/lib/x86_64-linux-gnu/gazebo-11/plugins:$(dirname "$plugin"):$LD_LIBRARY_PATH"
export GAZEBO_MODEL_PATH="$MODEL_ROOT/drone_models:$MODEL_ROOT/sensor_models:$px/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models"
export GAZEBO_MODEL_DATABASE_URI="" ROS_IP=127.0.0.1 GAZEBO_IP=127.0.0.1
export PX4_SIM_MODEL=gazebo-classic_sunray PX4_SIM_SPEED_FACTOR=1
export ROS_MASTER_URI=http://127.0.0.1:11806 GAZEBO_MASTER_URI=http://127.0.0.1:11807 ROS_HOME="$run/ros"
export GEOGRAPHICLIB_DATA=$lab/Sunray/External_Module/geographic-lib OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for py in "$HOME"/sunray-sim-runs/run-*/env/bin/python;do
 if "$py" -c 'import scipy,numpy' 2>/dev/null;then break;fi
done
python3 sitl_probe.py world
python3 mount.py
mkdir -p sensor/livox_mid360
cp -r "$MODEL_ROOT/sensor_models/livox_mid360/." sensor/livox_mid360/
sed -i 's/0 0 0.1 0 0 0<\/pose>/0 0 0.1 0 0.785398163397 0<\/pose>/' sensor/livox_mid360/livox_mid360.sdf
export GAZEBO_MODEL_PATH="$run/sensor:$MAP/gazebo_models-master:$GAZEBO_MODEL_PATH"
pids=()
launch(){ local log=$1;shift; setsid "$@" > "$out/$log.log" 2>&1 & pids=($! "${pids[@]}"); }
cleanup(){
 echo "$?" > "$out/exit.txt"
 for id in "${pids[@]}";do kill -INT -- -"$id" 2>/dev/null || :;done
 sleep 2
 for id in "${pids[@]}";do kill -TERM -- -"$id" 2>/dev/null || :;done
 cp *.csv *.json *.npz *.world *.png "$out" 2>/dev/null || :
}
trap cleanup EXIT
launch master roscore -p 11806
sleep 3
launch server gzserver --verbose -s libgazebo_ros_api_plugin.so sunray.world
for n in {1..50};do grep -qi '0100007F:11D0 .* 0A ' /proc/net/tcp && break;sleep .4;done
grep -qi '0100007F:11D0 .* 0A ' /proc/net/tcp
cd instance
launch vehicle "$build/bin/px4" "$build/etc" -s etc/init.d-posix/rcS -i 0 -d
cd ..
for n in {1..100};do grep -q "Simulator connected on TCP port 4560" "$out/vehicle.log" && break;sleep .2;done
sleep 2
launch mavros roslaunch mavros px4.launch fcu_url:=udp://127.0.0.1:14540@127.0.0.1:14580 gcs_url:=
export RUN_LOG="$out"
launch reference python3 truth.py
launch fusion "$py" -u fusion.py
if [[ "$1" == sensors ]];then
 sleep 18
 rostopic list |grep -E 'depth|livox'
 tail -12 "$out/fusion.log"
else
 timeout 600 "$py" -u inspect_wall.py 2>&1 | tee "$out/task.log"
fi
