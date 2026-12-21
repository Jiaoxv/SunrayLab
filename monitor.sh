#!/bin/bash
set -e
r=$1
b=$HOME/sunray-lab/px4/build/px4_sitl_default/bin
{
echo '<meta charset=utf-8><style>body{background:#071e29;color:#e5f4ef;margin:45px;font:18px Segoe UI}h3{color:#54d1b3}div{display:flex;gap:50px}pre{white-space:pre-wrap;font:16px/1.42 Consolas}</style><h2>Sunray-150　/　PX4 SITL　 ·　 Gazebo Classic　 /　'"${r##*/}"'</h2><div><section><h3>PX4　·　uORB</h3><pre>'
"$b/px4-listener" vehicle_local_position |grep -E 'TOPIC|timestamp:| [xyz]:| v[xyz]:|valid:|heading:'
"$b/px4-listener" vehicle_status |grep -E 'TOPIC|arming_state:|nav_state:|failsafe:'
echo '</pre></section><section style="width:680px"><h3>Mission　·　ROS / map</h3><pre>'
tail -13 "$r/task.log"
echo '</pre></section></div>'
} > "$r/monitor.html"

