#!/bin/bash
set -eo pipefail
report="$1"
base=$PWD
exec > >(tee "$report/trial.log") 2>&1
source /opt/ros/noetic/setup.bash
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11481 GAZEBO_MASTER_URI=http://127.0.0.1:11482
export GAZEBO_IP=127.0.0.1 GAZEBO_MODEL_DATABASE_URI="" GAZEBO_PLUGIN_PATH="$base" ROS_HOME="$base/ros"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for py in "$HOME"/sunray-sim-runs/run-*/env/bin/python;do
    if [[ -x "$py" ]] && "$py" -c 'import scipy,numpy' 2>/dev/null;then break;fi
done
gazebo_version=$(pkg-config --modversion gazebo)
echo "Gazebo $gazebo_version"
g++ -shared -fPIC -O2 sensor.cc $(pkg-config --cflags --libs gazebo) -std=c++17 -o libscan.so
mkdir -p ws/src
cp -R lidar/pipe_detection2 ws/src
(cd ws && catkin_make -j1 -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_CXX_FLAGS=-g0) > "$report/catkin.log" 2>&1 || { tail -n 30 "$report/catkin.log"; exit 2; }
source ws/devel/setup.bash
export PYTHONPATH="$base:$PYTHONPATH"
"$py" -c 'import sys;sys.path.append("/usr/lib/python3/dist-packages");import rospy,numpy,scipy;print(numpy.__version__,scipy.__version__)'
run_case(){
    local name="$1"
    export ROS_HOME="$base/$name/ros"
    mkdir -p "$base/$name" "$report/$name";cd "$base/$name"
    if [[ $name == surprise ]];then export EXTRA_COLUMN=1;else unset EXTRA_COLUMN;fi
    local rc=0
    echo "START $name"
    roslaunch pipe_detection2 lab.launch track_csv:="$PWD/tracks.csv" > detector.log 2>&1 &
    local id=$!
    for ((k=0;k<50;k++));do
        if [[ -e tracks.csv ]];then break;fi
        if ! kill -0 "$id" 2>/dev/null;then tail -30 detector.log;rc=1;break;fi
        sleep .5
    done
    if [[ $rc == 0 ]];then
        timeout --kill-after=12 400 "$py" -u ../mission.py || rc=$?
    fi
    kill -INT "$id" 2>/dev/null || true
    for ((k=0;k<20;k++));do
        kill -0 "$id" 2>/dev/null || break
        sleep .25
    done
    kill -TERM "$id" 2>/dev/null || true
    wait "$id" 2>/dev/null || true
    cp -r ./*.csv ./*.json ./*.log ./*.npz scanned.world "$report/$name/" 2>/dev/null || true
    if [[ $rc != 0 ]];then tail -25 server.log detector.log || true;fi
    echo "$name exit=$rc" | tee -a "$report/status.txt"
    cd "$base";return "$rc"
}
res=0
run_case static || res=1
export ROS_MASTER_URI=http://127.0.0.1:11483 GAZEBO_MASTER_URI=http://127.0.0.1:11484
run_case surprise || res=1
echo "DONE $res" | tee -a "$report/status.txt"
exit "$res"
