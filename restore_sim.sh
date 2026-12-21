#!/bin/bash
# Complete interrupted vendor submodule checkouts. Only materialize absent files.
set -eo pipefail
out=$1
lab=$HOME/sunray-lab
cd "$lab/px4"
exec 9>"$lab/px4.lock"
flock -n 9 || exit 4
export GIT_TERMINAL_PROMPT=0 GIT_ALLOW_PROTOCOL=https
export CMAKE_BUILD_PARALLEL_LEVEL=4 DONT_RUN=1
source "$lab/buildenv/bin/activate"
test "$(git rev-parse HEAD)" = 3c0f1446ec13fa199dcbfc5cf4bd6c24176806df
git describe --tags --always
for m in src/lib/heatshrink/heatshrink src/modules/mavlink/mavlink;do
    test "$(git -C "$m" rev-parse HEAD)" = "$(git rev-parse HEAD:"$m")"
    echo "Checking $m"
    git -C "$m" status --short | head -10 || true
    if [[ -z "$(git -C "$m" ls-files | head -1)" ]];then git -C "$m" read-tree HEAD;fi
    git -C "$m" archive HEAD | tar --skip-old-files -xf - -C "$m"
    git -C "$m" ls-files | head -12 || true
    for n in 1 2 3;do
        if timeout 65 git -C "$m" -c http.version=HTTP/1.1 submodule update --init --recursive --depth 1;then break;fi
    done
    git -C "$m" submodule status --recursive
done
test -s src/lib/heatshrink/heatshrink/heatshrink_decoder.c
echo 'Decoder present'
ls -la src/modules/mavlink/mavlink | head -35 || true
if [[ -e src/modules/mavlink/mavlink/pymavlink/.git ]];then
    git -C src/modules/mavlink/mavlink/pymavlink archive HEAD | tar --skip-old-files -xf - -C src/modules/mavlink/mavlink/pymavlink
fi
git submodule status --recursive > "$out/px-status.txt" || true
function install_py(){
    for index in https://mirrors.aliyun.com/pypi/simple/ https://pypi.tuna.tsinghua.edu.cn/simple/ https://pypi.org/simple;do
        if python -m pip install --disable-pip-version-check --index-url "$index" --retries 2 --timeout 20 --prefer-binary "$@";then return 0;fi
    done
    return 1
}
python -c 'import kconfiglib,em,genmsg,sympy,cerberus,jinja2,toml' || install_py kconfiglib==14.1.0 empy==3.3.4 pyros-genmsg sympy==1.10.1 cerberus jinja2 toml
python -c 'import pymavlink' || install_py 'pymavlink==2.4.41' || true
build=build/px4_sitl_default
for trial in 1 2 3;do
    log="$out/attempt$trial.log"
    echo "Building SITL, attempt $trial"
    if timeout 1450 make -j4 px4_sitl_default gazebo-classic > "$log" 2>&1;then
        test -x "$build/bin/px4"
        plugin=$(find "$build" -type f -name libgazebo_mavlink_interface.so -print -quit)
        test -s "$plugin"
        sha256sum "$build/bin/px4" "$plugin" > "$out/binaries.txt"
        echo PX4_BUILD_OK
        exit 0
    fi
    tail -15 "$log" | cut -c1-200
    if grep -q "No module named" "$log";then
        install_py 'pyulog<1.2' argcomplete 'matplotlib<3.8' 'numpy<1.25' 'pymavlink==2.4.41' 'nunavut<2.4' jsonschema pkgconfig || true
    elif grep -Eq 'Killed signal|spawn: Resource temporarily' "$log";then export CMAKE_BUILD_PARALLEL_LEVEL=2
    elif grep -Eq 'does not match the expected format|version too low' "$log";then
        echo 'Cannot validate vendor release tag. No release metadata has been fabricated.';exit 6
    else
        break
    fi
done
exit 2
