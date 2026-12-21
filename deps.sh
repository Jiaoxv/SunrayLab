#!/usr/bin/env bash
# Focal-only sources for this run. Leave the system source lists unchanged.
set -eo pipefail
export LC_ALL=C.UTF-8
ros=(ros-noetic-gazebo-dev ros-noetic-laser-geometry ros-noetic-mavros ros-noetic-mavros-extras ros-noetic-gazebo-ros-pkgs ros-noetic-cv-bridge ros-noetic-tf2-sensor-msgs ros-noetic-image-transport ros-noetic-geographic-msgs ros-noetic-tf2-geometry-msgs ros-noetic-tf2-eigen ros-noetic-eigen-conversions ros-noetic-tf-conversions    ros-noetic-angles )
native=(ninja-build libarmadillo-dev libxml2-dev libtinyxml-dev python3-jinja2 python3-numpy python3-pip python3-yaml libeigen3-dev libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev libprotobuf-dev protobuf-compiler libopencv-dev libxml2-utils libtinyxml2-dev libyaml-cpp-dev libeigen3-dev libboost-all-dev libgeographic-dev liboctomap-dev libzmq3-dev zip unzip file python3-pip python3-empy python3-jinja2 python3-toml python3-yaml python3-serial python3-lxml python3-numpy python3-setuptools python3-wheel python3-requests python3-jsonschema python3-packaging python3-psutil python3-pygments python3-dev python3-six python3-future )
available(){
    local pkg
    for pkg in "$@";do
        if ! dpkg-query -W -f='${Status}' "$pkg" 2>/dev/null | grep -q 'install ok installed'; then return 1;fi
    done
}
if available "${ros[@]}" "${native[@]}";then exit 0;fi
sudo apt-get -o Acquire::Retries=3 install -y --no-install-recommends gpg curl ca-certificates
scratch=$(mktemp -d /tmp/sunray-apt-XXXXXXXX)
chmod 755 "$scratch"
mkdir -m 700 "$scratch/gnupg"
export GNUPGHOME="$scratch/gnupg"
fingerprint=C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654
getkey() {
    for key in /tmp/sunray-apt-*/ros.gpg /usr/share/keyrings/ros*.gpg; do
        if [[ -r "$key" ]] && gpg --batch --import "$key" && gpg --batch --with-colons --fingerprint "$fingerprint" | grep -q "fpr:::::::::$fingerprint:";then
            gpg --batch --export "$fingerprint" > "$scratch/ros.gpg"
            chmod 644 "$scratch/ros.gpg"
            test -s "$scratch/ros.gpg" && return 0
        fi
    done
    for url in "https://keyserver.ubuntu.com/pks/lookup?op=get&search=0x$fingerprint" https://raw.githubusercontent.com/ros/rosdistro/master/ros.key https://keyserver.ubuntu.com/pks/lookup?op=get\&search=0xC1CF6E31E6BADE8868B172B4F42ED6FBAB17C654 https://cdn.jsdelivr.net/gh/ros/rosdistro@master/ros.key; do
        if curl -fsSL --retry 2 --connect-timeout 15 --max-time 22 "$url" -o "$scratch/download" && gpg --batch --import "$scratch/download" && gpg --batch --with-colons --fingerprint "$fingerprint" | grep -q "fpr:::::::::$fingerprint:";then
            gpg --batch --export "$fingerprint" > "$scratch/ros.gpg"
            chmod 644 "$scratch/ros.gpg"
            test -s "$scratch/ros.gpg" && return 0
        fi
    done
    return 1
}
sudo apt-get -o Acquire::Retries=3 install -y --no-install-recommends "${native[@]}" || true
getkey || { echo "Could not verify ROS repository key"; exit 1; }
# Keep Ubuntu sources and include one ROS mirror at a time.
opts=(-o "Dir::Etc::sourceparts=$scratch" -o Acquire::Retries=2 -o Acquire::http::Timeout=25 -o Acquire::https::Timeout=25 -o APT::Get::List-Cleanup=0)
for item in /etc/apt/sources.list.d/*.list /etc/apt/sources.list.d/*.sources;do
    if test -f "$item" && ! grep -Eq 'packages.ros.org|/ros/ubuntu' "$item";then cp "$item" "$scratch/";fi
done
install_group(){
    local k
    for k in 1 2 3 4;do
        if sudo apt-get "${opts[@]}" install -y --no-install-recommends "$@";then return 0;fi
        echo "APT incomplete: retry $k with previously verified archives"
        sleep 4
    done
    return 1
}
for host in http://packages.ros.org/ros/ubuntu https://mirrors.ustc.edu.cn/ros/ubuntu;do
    echo "Testing Focal ROS package index: $host"
    printf 'deb [arch=amd64 signed-by=%s/ros.gpg] %s focal main\n' "$scratch" "$host" > "$scratch/sunray.list"
    chmod 644 "$scratch/sunray.list"
    if ! sudo apt-get "${opts[@]}" update;then continue;fi
    install_group "${native[@]}" || continue
    if install_group "${ros[@]}";then exit 0;fi
done
exit 1
