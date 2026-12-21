#!/bin/bash
set -eo pipefail
out="$1"
lab="$HOME/sunray-lab"
source /opt/ros/noetic/setup.bash
ws="$lab/ros_build"
export ROS_MASTER_URI=http://127.0.0.1:11594 GAZEBO_MASTER_URI=http://127.0.0.1:11595
export ROS_IP=127.0.0.1 GAZEBO_IP=127.0.0.1 GAZEBO_MODEL_DATABASE_URI=""
export ROS_HOME="$PWD/ros-home"
mkdir -p "$ROS_HOME"
run=$PWD
cd "$ws/build"
make -j2 sunray_msgs_generate_messages_cpp quadrotor_msgs_generate_messages_cpp traj_utils_generate_messages_cpp livox_laser_simulation_generate_messages_cpp
test -r "$ws/devel/include/sunray_msgs/UAVControlCMD.h"
echo 'UAVControlCMD.h verified'
make -j2 traj_utils_generate_messages_py quadrotor_msgs_generate_messages_py
make -j2 livox_laser_simulation
make -j2 ego_planner_node traj_server || make -j1 ego_planner_node traj_server
make -j2 point_cloud_transform positionCmd2sunray || echo 'Separate conversion utility failed'
source "$ws/devel/setup.bash"
python3 -c "from traj_utils.msg import Bspline; print('Python message:', Bspline._type)"
export GAZEBO_PLUGIN_PATH="$ws/devel/lib:${GAZEBO_PLUGIN_PATH:-}"
export GAZEBO_MODEL_PATH="$lab/Sunray/Simulation/sunray_simulator/models/drone_models:$lab/Sunray/Simulation/sunray_simulator/models/sensor_models"
cd "$run"
python3 rig.py scene
cp rig.world ego.launch "$out/"
roslaunch ego.launch > "$out/ego.log" 2>&1 &
a=$!
b=''
finish(){
  set +e
  if [[ -n "$b" ]];then kill -TERM "$b" 2>/dev/null;fi
  kill -INT "$a" 2>/dev/null
  for file in rig.json ray_hits.json;do if test -f "$file";then cp "$file" "$out/";fi;done
}
trap finish EXIT
for ((i=0;i<40;i++));do
    if rosnode list 2>/dev/null | grep -q 'ego_planner_node';then break;fi
    sleep .5
done
gzserver --verbose -s libgazebo_ros_api_plugin.so rig.world > "$out/rig.log" 2>&1 &
b=$!
sleep 3
rostopic list > "$out/topics.txt"
timeout 85 python3 -u rig.py test
echo 'LIVOX_EGO_RIG_PASS'
