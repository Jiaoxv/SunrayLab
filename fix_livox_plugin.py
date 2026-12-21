#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
修复 livox_laser_simulation 在 Ubuntu 20.04 上编译失败的问题。

改动三处：
  1. CMakeLists.txt: 给库补上消息生成的依赖，解决 CustomMsg.h 找不到
  2. CMakeLists.txt: 把链接旧版 libprotobuf.so.9 改成系统 protobuf
  3. CMakeLists.txt / package.xml: 补齐 message_generation、message_runtime

用法：
    python3 fix_livox_plugin.py --dry-run     # 先看要改什么
    python3 fix_livox_plugin.py               # 正式修改（自动备份）

改完之后重新编译：
    cd ~/sunray_ws/src/Sunray
    ./build.sh -y gazebo_plugin
"""

import argparse
import os
import shutil
import sys

DEFAULT_DIR = os.path.expanduser(
    "~/sunray_ws/src/Sunray/Simulation/gazebo_plugin/livox_laser_simulation")

EDITS = [
    ("CMakeLists.txt",
     "target_link_libraries(livox_laser_simulation ${catkin_LIBRARIES} RayPlugin)",
     "target_link_libraries(livox_laser_simulation ${catkin_LIBRARIES} RayPlugin)\n"
     "add_dependencies(livox_laser_simulation ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})"),
    ("CMakeLists.txt",
     "        CATKIN_DEPENDS tf\n",
     "        CATKIN_DEPENDS tf message_runtime\n"),
    ("CMakeLists.txt",
     "target_link_libraries(livox_laser_simulation libprotobuf.so.9)",
     "find_package(Protobuf REQUIRED)\n"
     "target_link_libraries(livox_laser_simulation ${PROTOBUF_LIBRARIES})"),
    ("package.xml",
     "  <build_depend>tf</build_depend>\n",
     "  <build_depend>tf</build_depend>\n"
     "  <build_depend>message_generation</build_depend>\n"),
    ("package.xml",
     "  <exec_depend>tf</exec_depend>\n",
     "  <exec_depend>tf</exec_depend>\n"
     "  <exec_depend>message_runtime</exec_depend>\n"),
]

REMOVE_LINES = [
    ("package.xml", "  <build_depend>livox_ros_driver</build_depend>\n"),
]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--dir", default=DEFAULT_DIR, help="livox_laser_simulation 包目录")
    parser.add_argument("--dry-run", action="store_true", help="只显示要改的地方")
    args = parser.parse_args()

    pkg = os.path.expanduser(args.dir)
    cmake = os.path.join(pkg, "CMakeLists.txt")
    manifest = os.path.join(pkg, "package.xml")

    if not os.path.isfile(cmake) or not os.path.isfile(manifest):
        print("找不到包文件，确认路径对不对：%s" % pkg)
        print("里面应该有 CMakeLists.txt 和 package.xml")
        return 1

    texts = {}
    for name in ("CMakeLists.txt", "package.xml"):
        with open(os.path.join(pkg, name), "r", encoding="utf-8") as f:
            texts[name] = f.read()

    changed = []
    for name, old, new in EDITS:
        if new.strip() and new in texts[name]:
            print("[跳过] %s 已经是改过的样子" % name)
            continue
        if old not in texts[name]:
            print("[警告] %s 里找不到要替换的内容：" % name)
            print("        %s" % old.strip().replace("\n", " / "))
            continue
        texts[name] = texts[name].replace(old, new, 1)
        changed.append((name, old.strip().replace("\n", " / "), new.strip().replace("\n", " / ")))
        print("[修改] %s" % name)
        print("        - %s" % old.strip().replace("\n", " / "))
        print("        + %s" % new.strip().replace("\n", " / "))

    for name, line in REMOVE_LINES:
        if line in texts[name]:
            texts[name] = texts[name].replace(line, "", 1)
            changed.append((name, line.strip(), "(删除)"))
            print("[修改] %s：删掉不存在的依赖 %s" % (name, line.strip()))

    if not changed:
        print("\n没有需要改动的地方，可能已经修过了。")
        return 0

    if args.dry_run:
        print("\n干跑模式，未写入文件。去掉 --dry-run 正式执行。")
        return 0

    for name in ("CMakeLists.txt", "package.xml"):
        shutil.copyfile(os.path.join(pkg, name), os.path.join(pkg, name + ".bak"))
        with open(os.path.join(pkg, name), "w", encoding="utf-8") as f:
            f.write(texts[name])
    print("\n已修改 %d 处，原文件备份为 *.bak" % len(changed))
    print("\n下一步重新编译：")
    print("  cd ~/sunray_ws/src/Sunray && ./build.sh -y gazebo_plugin")
    return 0


if __name__ == "__main__":
    sys.exit(main())
