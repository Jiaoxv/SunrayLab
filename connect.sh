#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
base=$PWD
lab=$HOME/sunray-lab
px=$lab/px4
build=$px/build/px4_sitl_default
run=$(mktemp -d "$lab/connect-XXXXXXXX")
out="$base/inspect/$(basename "$run")"
mkdir -p "$out"
cp sitl_probe.py tilt.py core/config/scene.json results/trial-SJmvN3qj/static/scanned.world "$run/"
cd "$run"
exec > >(tee "$out/progress.log") 2>&1
trap 'rc=$?;echo "EXIT=$rc" > "$out/status.txt"' EXIT
test -x "$build/bin/px4"
plugin="$build/build_gazebo-classic/libgazebo_mavlink_interface.so"
test -s "$plugin"
echo "Using the existing SITL build. Passive simulation tests only."
source /opt/ros/noetic/setup.bash
source "$lab/ros_build/devel/setup.bash"
export MODEL_ROOT=$lab/Sunray/Simulation/sunray_simulator/models
export GAZEBO_PLUGIN_PATH="$lab/ros_build/devel/lib:$(dirname "$plugin"):/opt/ros/noetic/lib"
export LD_LIBRARY_PATH="$(dirname "$plugin"):$LD_LIBRARY_PATH"
export GAZEBO_MODEL_PATH="$MODEL_ROOT/drone_models:$MODEL_ROOT/sensor_models:$px/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models"
export GAZEBO_MODEL_DATABASE_URI="" ROS_IP=127.0.0.1 GAZEBO_IP=127.0.0.1
export PX4_SIM_MODEL=gazebo-classic_sunray PX4_SIM_SPEED_FACTOR=1
mkdir -p ros instance tilt
function stop_local(){
    local pid
    for pid in "$@";do kill -TERM "$pid" 2>/dev/null || true;done
}
(
    cd tilt
    cp ../scanned.world ../scene.json .
    export ROS_MASTER_URI=http://127.0.0.1:11794 GAZEBO_MASTER_URI=http://127.0.0.1:11795 ROS_HOME="$run/ros/tilt"
    python3 ../tilt.py world
    roscore -p 11794 > "$out/tilt-master.log" 2>&1 &
    core=$!
    trap 'stop_local "$core"' EXIT
    sleep 3
    gzserver --verbose -s libgazebo_ros_api_plugin.so tilt.world > "$out/tilt-server.log" 2>&1 &
    gz=$!
    trap 'stop_local "$gz" "$core"' EXIT
    sleep 3
    rc=0
    timeout 45 python3 -u ../tilt.py measure || rc=$?
    cp tilt.json first_*.csv "$out/" 2>/dev/null || true
    echo "TILT_EXIT=$rc" | tee "$out/tilt.status"
    exit "$rc"
) > "$out/tilt.log" 2>&1 &
bench=$!
(
    export ROS_MASTER_URI=http://127.0.0.1:11796 GAZEBO_MASTER_URI=http://127.0.0.1:11797 ROS_HOME="$run/ros/vehicle"
    python3 sitl_probe.py world
    roscore -p 11796 > "$out/master.log" 2>&1 &
    core=$!
    trap 'stop_local "$core"' EXIT
    sleep 3
    gzserver --verbose -s libgazebo_ros_api_plugin.so sunray.world > "$out/server.log" 2>&1 &
    gz=$!
    trap 'stop_local "$gz" "$core"' EXIT
    for n in {1..45};do
        if grep -q 'bind failed' "$out/server.log";then tail -3 "$out/server.log";exit 7;fi
        if grep -qi '0100007F:11D0 .* 0A ' /proc/net/tcp;then break;fi
        sleep .5
    done
    grep -i '0100007F:11D0 .* 0A ' /proc/net/tcp >/dev/null || { echo 'No loopback listener';tail -6 "$out/server.log";exit 8; }
    echo "Loopback verified, starting Sunray PX4 in a separate simulation directory"
    (cd instance && exec "$build/bin/px4" "$build/etc" -s etc/init.d-posix/rcS -i 0 -d) > "$out/vehicle.log" 2>&1 &
    vehicle=$!
    trap 'stop_local "$vehicle" "$gz" "$core"' EXIT
    rc=0
    timeout 82 python3 -u sitl_probe.py listen || rc=$?
    if [[ -f gazebo.json ]];then cp gazebo.json "$out/";fi
    rostopic list > "$out/topics.txt" || true
    kill -0 "$vehicle"
    for topic in sensor_combined vehicle_status vehicle_local_position;do
        timeout 6 "$build/bin/px4-listener" "$topic" -n 1 > "$out/$topic.txt" 2>&1 || true
    done
    tail -8 "$out/vehicle.log"
    if grep -q 'gyro_rad' "$out/sensor_combined.txt" && grep -q 'arming_state' "$out/vehicle_status.txt" && [[ "$rc" = 0 ]];then
        echo SUNRAY_SITL_TELEMETRY_PASS
    else
        echo 'Telemetry incomplete'
        exit 3
    fi
) &
main=$!
rc=0;wait "$main" || rc=$?
echo "SITL_EXIT=$rc" | tee "$out/vehicle.status"
t=0;wait "$bench" || t=$?
tail -6 "$out/tilt.log"
exit $((rc!=0 || t!=0))
