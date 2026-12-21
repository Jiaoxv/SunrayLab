#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
base=$PWD
lab=$HOME/sunray-lab
run=$(mktemp -d "$lab/sitl-XXXXXXXX")
out="$base/inspect/$(basename "$run")"
mkdir -p "$out"
cp sitl_probe.py results/trial-SJmvN3qj/static/scanned.world "$run/"
cd "$run"
exec > >(tee "$out/progress.log") 2>&1
trap 'rc=$?; echo "SITL_EXIT=$rc" > "$out/status.txt"' EXIT
echo "Local simulation test. Waiting for earlier build lock. Output: $out"
exec 9>"$lab/px4.lock"
flock -w 800 9
px=$lab/px4
build=$px/build/px4_sitl_default
cd "$px"
test "$(git rev-parse HEAD)" = 3c0f1446ec13fa199dcbfc5cf4bd6c24176806df
test -s src/lib/heatshrink/heatshrink/heatshrink_decoder.c
export GIT_TERMINAL_PROMPT=0 GIT_ALLOW_PROTOCOL=https DONT_RUN=1 CMAKE_BUILD_PARALLEL_LEVEL=4
source "$lab/buildenv/bin/activate"
# Vendor base https://wiki.yundrone.cn/docs/PX4-fang-zhen-bian-yi-yu-pei-zhi
# Annotated development marker only on this dedicated simulation checkout. No push.
if [[ "$(git describe --tags --always)" = v0.0.0-lab ]];then
    git -c user.name='Local SITL' -c user.email='simulation@localhost.invalid' tag -a v1.15.2-0.0.1-dev -m 'Local simulation build of YunDrone 3c0f144, not a vendor release' HEAD
fi
git describe --tags --always
version_py=$px/src/lib/version/px_update_git_header.py
restore_metadata(){
    if [[ -f "$run/version.original" ]] && cmp -s "$version_py" "$run/version.sitl";then
        cp "$run/version.original" "$version_py"
    fi
}
trap 'rc=$?; restore_metadata; echo "SITL_EXIT=$rc" > "$out/status.txt"' EXIT
# A shallow, unused NuttX checkout can have no tags. Exclude only that RTOS's
# metadata on the POSIX target. Keep PX4 validation and MAVLink metadata.
rtos=platforms/nuttx/NuttX/nuttx
if [[ -e "$rtos/.git" ]] && ! git -C "$rtos" tag -l | grep -E '^nuttx-[0-9]+\.[0-9]+\.[0-9]+' >/dev/null;then
    git diff --quiet -- "$version_py"
    cp "$version_py" "$run/version.original"
    sed "s@^if (os.path.exists('platforms/nuttx/NuttX/nuttx/.git')):@if False:  # POSIX SITL only@" "$version_py" > "$run/version.sitl"
    cp "$run/version.sitl" "$version_py"
    echo "POSIX build omits unavailable NuttX metadata"
fi
python src/lib/version/px_update_git_header.py "$run/version.h" --validate
echo "Version check passed"
function compile_sim(){
    local log=$1
    shift
    timeout 1800 "$@" > "$out/$log.log" 2>&1 &
    local pid=$!
    while kill -0 "$pid" 2>/dev/null;do
        if [[ -s "$out/$log.log" ]];then tail -1 "$out/$log.log" | cut -c1-155 || true;fi
        sleep 8
    done
    if ! wait "$pid";then
        tail -16 "$out/$log.log" | cut -c1-225
        return 1
    fi
}
# Configure with the correct version even if ninja is reusing an earlier cache.
cmake -S "$px" -B "$build" > "$out/configure.log" 2>&1 || { tail -22 "$out/configure.log";exit 2; }
if ! compile_sim firmware ninja -C "$build" -j4 px4;then
    if grep -q 'No module named' "$out/firmware.log";then
        python -m pip install --disable-pip-version-check --prefer-binary -i https://mirrors.aliyun.com/pypi/simple/ 'pyulog<1.2' 'numpy<1.25' 'pymavlink==2.4.41' 'nunavut<2.4' empy==3.3.4 jsonschema toml
    fi
    compile_sim retry ninja -C "$build" -j2
fi
test -x "$build/bin/px4"
echo 'PX4_BINARY_OK'
ninja -C "$build" -t targets all > "$run/targets"
grep -E '^.*(gazebo-classic|sitl_gazebo).*: phony' "$run/targets" | head -20 > "$out/targets.txt" || true
if grep -q '^sitl_gazebo-classic:' "$run/targets";then
    target=sitl_gazebo-classic
else
    target=gazebo-classic
fi
compile_sim plugins ninja -C "$build" -j3 "$target" || compile_sim plugins_retry ninja -C "$build" -j1 "$target"
plugin=$(find "$build" -name libgazebo_mavlink_interface.so -print -quit)
test -s "$plugin"
sha256sum "$build/bin/px4" "$plugin" > "$out/binaries.txt"
echo PX4_BUILD_OK
restore_metadata
unset DONT_RUN
deactivate
source /opt/ros/noetic/setup.bash
source "$lab/ros_build/devel/setup.bash"
cd "$run"
export MODEL_ROOT=$lab/Sunray/Simulation/sunray_simulator/models
export GAZEBO_PLUGIN_PATH="$lab/ros_build/devel/lib:$(dirname "$plugin"):/opt/ros/noetic/lib"
export LD_LIBRARY_PATH="$(dirname "$plugin"):$LD_LIBRARY_PATH"
export GAZEBO_MODEL_PATH="$MODEL_ROOT/drone_models:$MODEL_ROOT/sensor_models:$px/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models"
export GAZEBO_MODEL_DATABASE_URI="" ROS_MASTER_URI=http://127.0.0.1:11694 GAZEBO_MASTER_URI=http://127.0.0.1:11695
export ROS_IP=127.0.0.1 GAZEBO_IP=127.0.0.1 ROS_HOME="$run/ros"
export PX4_SIM_MODEL=gazebo-classic_sunray PX4_SIM_SPEED_FACTOR=1
mkdir -p ros instance
python3 sitl_probe.py world
pids=()
function cleanup(){
    local rc=$?
    set +e
    for pid in "${pids[@]}";do kill -TERM "$pid" 2>/dev/null;done
    if [[ -f gazebo.json ]];then cp gazebo.json "$out/";fi
    echo "SITL_EXIT=$rc" | tee "$out/status.txt"
}
trap cleanup EXIT
roscore -p 11694 > "$out/master.log" 2>&1 &
pids+=($!)
for n in {1..25};do if rosnode list >/dev/null 2>&1;then break;fi;sleep .5;done
gzserver --verbose -s libgazebo_ros_api_plugin.so sunray.world > "$out/server.log" 2>&1 &
pids+=($!)
sleep 3
(cd instance && exec "$build/bin/px4" "$build/etc" -s etc/init.d-posix/rcS -i 0 -d) > "$out/vehicle.log" 2>&1 &
vehicle=$!
pids+=($vehicle)
rc=0
timeout 82 python3 -u sitl_probe.py listen || rc=$?
rostopic list > "$out/topics.txt" || true
kill -0 "$vehicle"
for topic in sensor_combined vehicle_status vehicle_local_position;do
    timeout 6 "$build/bin/px4-listener" "$topic" -n 1 > "$out/$topic.txt" 2>&1 || true
done
tail -12 "$out/vehicle.log"
if grep -q 'gyro_rad' "$out/sensor_combined.txt" && grep -q 'arming_state' "$out/vehicle_status.txt" && [[ "$rc" = 0 ]];then
    echo SUNRAY_SITL_TELEMETRY_PASS
else
    echo 'Telemetry incomplete'
    exit 3
fi
