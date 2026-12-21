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
if test -d "$base/assets/gazebo_models-master";then export MAP="$base/assets";else export MAP=${MAP:-$lab/maps-gGXWModN};fi
exec 9>"$lab/fleet.lock"
flock -w 15 9 || { echo "Another local simulation still holds fleet.lock" >&2;exit 4; }
python3 - <<'END'
import socket
for port in (11806,11807,4560):
    with socket.socket() as s:
        if s.connect_ex(('127.0.0.1',port))==0:raise SystemExit('Port busy '+str(port))
END
cp -r *.py *.launch legacy residential.world layout.json "$run/"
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
 cp *.csv *.json *.npz *.world *.launch *.png "$out" 2>/dev/null || :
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
for n in {1..100};do test -s "$out/vehicle.log" && grep -q "Simulator connected on TCP port 4560" "$out/vehicle.log" && break;sleep .2;done
sleep 2
grep -q 'Simulator connected on TCP port 4560' "$out/vehicle.log"
test "$(readlink /proc/${pids[0]}/cwd)" = "$run/instance"
# Apply only to the PX4 SITL process just started in this isolated instance.
(cd instance
 "$build/bin/px4-param" set LNDMC_Z_VEL_MAX 0.18
 "$build/bin/px4-param" set MPC_LAND_SPEED 0.32
 "$build/bin/px4-param" set MPC_LAND_CRWL 0.22
 "$build/bin/px4-param" show MPC_LAND_SPEED
 "$build/bin/px4-param" show MPC_LAND_CRWL) > "$out/landing_params.log" 2>&1
launch mavros roslaunch mavros px4.launch fcu_url:=udp://127.0.0.1:14540@127.0.0.1:14580 gcs_url:=
export RUN_LOG="$out"
ws=$lab/trial-SJmvN3qj/ws
if ! test -x "$ws/devel/lib/pipe_detection2/pipe_cylinder_node";then
 ws=$run/ws
 mkdir -p ws/src
 cp -r "$base/pipe_detection2" ws/src/
 (cd ws && catkin_make -j2) > "$out/build.log"
fi
export ROS_PACKAGE_PATH="$ws/src:$ROS_PACKAGE_PATH" CMAKE_PREFIX_PATH="$ws/devel:$CMAKE_PREFIX_PATH"
launch reference python3 truth.py
launch ego roslaunch "$run/ego.launch"
launch detector roslaunch "$run/wall.launch" track_csv:="$run/tracks.csv"
launch fusion "$py" -u fusion.py
if [[ "$1" == sensors ]];then
 sleep 18
 rostopic list |grep -E 'depth|livox'
 tail -12 "$out/fusion.log"
else
 timeout 600 "$py" -u inspect_wall.py "$@" 2>&1 | tee "$out/task.log"
fi
