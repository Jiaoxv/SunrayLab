#!/bin/bash
set -eo pipefail
export GIT_TERMINAL_PROMPT=0
lab="$HOME/sunray-lab"
snap=$PWD
out="$1"
exec > >(tee "$out/build.log") 2>&1
source /opt/ros/noetic/setup.bash
echo "Building simulation components under $lab"
sudo -v
if ! bash deps.sh;then echo 'Dependencies partially installed';fi
rosversion -d
for pkg in gazebo_ros mavros ego_planner;do rospack find "$pkg" || true;done
# Only the autopilot simulator and its host dependencies are built.
prepare_px(){
    cd "$lab/px4"
    exec 9>"$lab/px4.lock"
    flock -n 9 || return 4
    export GIT_ALLOW_PROTOCOL=https
    git rev-parse HEAD
    git submodule status --recursive > "$out/status-before.txt" || true
    for m in Tools/simulation/gazebo-classic/sitl_gazebo-classic src/modules/mavlink/mavlink src/drivers/gps/devices src/lib/events/libevents src/lib/heatshrink/heatshrink src/lib/crypto/monocypher src/modules/uxrce_dds_client/Micro-XRCE-DDS-Client;do
        timeout 100 git -c http.version=HTTP/1.1 submodule update --init --depth 1 --recursive "$m" || echo "Missing PX4 dependency: $m"
    done
    git submodule status --recursive > "$out/status-after.txt" || true
    /usr/bin/python3 -m venv --system-site-packages "$lab/buildenv"
    source "$lab/buildenv/bin/activate"
    python -m pip install --disable-pip-version-check --retries 3 --timeout 25 'pip==24.0' || true
    python -m pip install --disable-pip-version-check --retries 4 --timeout 30 'empy==3.3.4' 'kconfiglib==14.1.0' 'pyros-genmsg' 'sympy==1.10.1' 'jinja2<3.2' 'numpy<1.25' 'matplotlib<3.8' 'pyserial' 'pymavlink<2.4.44' 'pkgconfig' 'pyulog<1.2' 'cerberus' 'nunavut<2.4' 'future' 'argcomplete' 'packaging' 'jsonschema' || true
    export CMAKE_BUILD_PARALLEL_LEVEL=3 PX4_SIM_SPEED_FACTOR=1 DONT_RUN=1
    timeout 1500 make -j3 px4_sitl_default gazebo-classic
    test -x build/px4_sitl_default/bin/px4
    find build/px4_sitl_default -name 'libgazebo_mavlink_interface.so' -print
}
prepare_sun(){
    cd "$lab/Sunray"
    export GIT_ALLOW_PROTOCOL=https
    if [[ ! -d Simulation/sunray_simulator ]];then
        timeout 240 git -c http.version=HTTP/1.1 submodule update --init --depth 1 Simulation || true
    fi
    git rev-parse HEAD
    git submodule status || true
    find . -name .git -prune -o -type f \( -name '*.launch' -o -name package.xml -o -name CMakeLists.txt -o -name '*.sdf' -o -name '*.jinja' -o -name '*.msg' -o -name '*.xml' -o -name '*.yaml' -o -name '*.sh' -o -name '*fsm.cpp' -o -name 'positionCmd2sunray.cpp' \) -size -500k -print0 | tar -czf "$out/sun-config.tgz" --null -T -
    cd "$lab"
    mkdir -p ros_build/src
    cd ros_build/src
    for src in "$lab/Sunray/General_Module"/{sunray_common/sunray_msgs,sunray_planner_utils} "$lab/Sunray/External_Module/ego-planner-swarm/src/planner"/{bspline_opt,path_searching,plan_env,plan_manage,traj_utils} "$lab/Sunray/External_Module/ego-planner-swarm/src/uav_simulator/Utils"/{cmake_utils,multi_map_server,pose_utils,quadrotor_msgs,uav_utils} "$lab/Sunray/Simulation/sunray_simulator";do
        if [[ -f "$src/package.xml" && ! -e "$(basename "$src")" ]];then ln -s "$src" .;fi
    done
    if [[ -d "$lab/Sunray/Simulation/gazebo_plugin/livox_laser_simulation" && ! -d livox_laser_simulation ]];then
        cp -R "$lab/Sunray/Simulation/gazebo_plugin/livox_laser_simulation" .
        python3 "$snap/fix_livox_plugin.py" --dir "$PWD/livox_laser_simulation" || true
    fi
    mkdir -p sunray_common
    if [[ ! -e sunray_common/common_lib ]];then ln -s "$lab/Sunray/General_Module/sunray_common/common_lib" sunray_common/common_lib;fi
    cd ..
    catkin_make -j2 -DPYTHON_EXECUTABLE=/usr/bin/python3
}
if [[ "$2" == sun ]];then
    prepare_sun > "$out/sun.log" 2>&1
    echo 'Sunray build completed'
    exit 0
fi
set +e
(set -e;prepare_sun) > "$out/sun.log" 2>&1 &
sun=$!
(set -e;prepare_px) > "$out/px4.log" 2>&1 &
px=$!
wait "$sun";s=$?
wait "$px";p=$?
echo "Sunray exit $s, PX4 exit $p"
tail -n 18 "$out/sun.log" "$out/px4.log"
exit $((s!=0 || p!=0))
