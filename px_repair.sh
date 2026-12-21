#!/bin/bash
set -eo pipefail
out="$1"
lab="$HOME/sunray-lab"
export GIT_TERMINAL_PROMPT=0 GIT_ALLOW_PROTOCOL=https
cd "$lab/px4"
exec 9>"$lab/px4.lock"
flock -n 9 || exit 4
cp CMakeLists.txt "$out/px4-cmake.txt"
cp src/lib/version/px_update_git_header.py "$out/px4-version.txt"
git status --short > "$out/git-status.txt"
# Shallow vendor exports may not include a tag. Mark this local SITL build explicitly.
git rev-parse HEAD
if [[ "$(git rev-parse HEAD)" = 3c0f1446ec13fa199dcbfc5cf4bd6c24176806df ]] && ! git describe --tags --match 'v[0-9]*' >/dev/null 2>&1;then
    git -c user.name='Local SITL' -c user.email='simulation@localhost.invalid' tag -a v1.15.2-0.0.1-dev -m 'Local simulation build of YunDrone 3c0f144, not a vendor release' HEAD
fi
for m in src/drivers/gps/devices src/modules/mavlink/mavlink src/lib/events/libevents Tools/simulation/gazebo-classic/sitl_gazebo-classic;do
    for retry in 1 2 3;do
        timeout 60 git -c http.version=HTTP/1.1 submodule update --init --depth 1 --recursive "$m" && break
    done
done
git submodule status --recursive > "$out/px-status.txt" || true
source "$lab/buildenv/bin/activate"
function packages(){
    for index in https://pypi.org/simple https://mirrors.aliyun.com/pypi/simple/ https://pypi.tuna.tsinghua.edu.cn/simple/ https://pypi.org/simple;do
        if python -m pip install --disable-pip-version-check --prefer-binary --index-url "$index" --retries 1 --timeout 12 "$@";then return 0;fi
    done
    return 1
}
packages kconfiglib==14.1.0 pyros-genmsg || true
packages empy==3.3.4 'numpy<1.25' 'jinja2<3.2' 'lxml<5' packaging pyserial future pyyaml || true
packages cerberus 'nunavut<2.4' 'sympy==1.10.1' pkgconfig || true
python -c "import menuconfig,genmsg,em,kconfiglib;print('PX4 python imports ready')" || true
export DONT_RUN=1 PX4_SIM_SPEED_FACTOR=1 CMAKE_BUILD_PARALLEL_LEVEL=3
timeout 1600 make -j3 px4_sitl_default gazebo-classic
test -x build/px4_sitl_default/bin/px4
find build/px4_sitl_default -name 'libgazebo_mavlink_interface.so'
echo PX4_BUILD_OK
