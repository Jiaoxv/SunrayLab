#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
out="$PWD/inspect";mkdir -p "$out"
exec > >(tee "$out/setup.log") 2>&1
source /etc/os-release
[[ $VERSION_ID == 20.04 && "$EUID" != 0 ]]
base="$HOME/sunray-lab"
mkdir -p "$base"
cd "$base"
df -h .
source /opt/ros/noetic/setup.bash
for p in mavros sunray_simulator ego_planner gazebo_ros;do rospack find "$p" || true;done
export GIT_TERMINAL_PROMPT=0
if ! command -v git;then sudo apt-get install -y --no-install-recommends git;fi
fetch(){
    local name="$1"; shift
    if ! git -C "$name" rev-parse HEAD >/dev/null 2>&1;then
        for url in "$@";do
            temp=$(mktemp -d "$base/src-XXXXXXXX")
            echo "Fetching $name from $url"
            if timeout 360 git -c http.version=HTTP/1.1 -c http.lowSpeedLimit=1024 -c http.lowSpeedTime=45 clone -q --depth 1 "$url" "$temp" && [[ ! -e "$name" ]];then mv "$temp" "$name";break;fi
        done
    fi
    git -C "$name" rev-parse HEAD || return 1
    echo "$name OK"
    git -C "$name" ls-files > "$out/$name-files.txt"
    if [[ "$name" == Sunray && -f Sunray/.gitmodules ]];then
        cat Sunray/.gitmodules
        timeout 240 git -C Sunray -c protocol.allow=never -c protocol.https.allow=always -c http.version=HTTP/1.1 submodule update --init --depth 1 Simulation || true
    fi
    if [[ "$name" == Sunray ]];then
        cd "$base/Sunray"
        find . -name .git -prune -o -type f \( -name '*.launch' -o -name 'package.xml' -o -name CMakeLists.txt -o -name 'build.sh' -o -name '*.msg' -o -name '*.sdf' -o -name '*.sdf.jinja' -o -name '.gitmodules' \) -size -600k -print0 | tar -czf "$out/configs.tgz" --null -T -
        cd "$base"
    else
        if [[ -f "$name/.gitmodules" ]];then cp "$name/.gitmodules" "$out/px4-modules.txt";fi
        if [[ -f "$name/Tools/setup/requirements.txt" ]];then cp "$name/Tools/setup/requirements.txt" "$out/px4-pip.txt";fi
        timeout 600 git -C "$name" -c protocol.allow=never -c protocol.https.allow=always -c http.version=HTTP/1.1 submodule update --init --recursive --depth 1 --jobs 3 || true
        git -C "$name" submodule status --recursive > "$out/submodules.txt" || true
    fi
}
(fetch Sunray https://gitee.com/yundrone_sunray2023/Sunray.git https://github.com/YunDrone-Team/Sunray.git || echo 'Sunray fetch incomplete') &
p=$!
(fetch px4 https://gitee.com/yundrone_sunray2023/sunray_px4.git || echo 'PX4 fetch incomplete') &
q=$!
wait "$p";wait "$q"
echo "Inspection finished"
