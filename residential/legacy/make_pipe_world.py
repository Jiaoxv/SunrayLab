#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
根据管线坐标生成 Gazebo 管道模型和对应的世界文件。

生成的模型放到 ~/.gazebo/models/<模型名>/，Gazebo 默认就会去那里找；
世界文件默认写到 ~/sunray_pipe.world，启动仿真时用 world:= 参数指定。

用法：
    # 用内置的示例管线
    python3 make_pipe_world.py

    # 用你的管线文件
    python3 make_pipe_world.py --pipe multi.json

    # 指定管子粗细和起点偏移
    python3 make_pipe_world.py --pipe multi.json --radius 0.06 --origin-x 1.0 --origin-y 1.0

生成的模型可以直接在 Gazebo 的 Insert 面板里找到，也可以被世界文件用 model:// 引用。
"""

import argparse
import json
import math
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

DEFAULT_PIPE = [(0.5, 0.0), (2.0, 0.0), (2.0, 1.5), (4.0, 1.5), (4.0, 0.0), (5.0, 0.0)]

MODEL_CONFIG = """<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.6">model.sdf</sdf>
  <author>
    <name>Sunray pipeline</name>
  </author>
  <description>Pipeline model for inspection simulation</description>
</model>
"""

VISUAL_TMPL = """      <visual name="{vname}">
        <pose>{pose}</pose>
        <geometry>
          <{shape}>
            <radius>{radius}</radius>
{extra}          </{shape}>
        </geometry>
        <material>
          <ambient>0.45 0.45 0.48 1</ambient>
          <diffuse>0.72 0.72 0.75 1</diffuse>
          <specular>0.2 0.2 0.2 1</specular>
        </material>
      </visual>
"""

COLLISION_TMPL = """      <collision name="{cname}">
        <pose>{pose}</pose>
        <geometry>
          <{shape}>
            <radius>{radius}</radius>
{extra}          </{shape}>
        </geometry>
      </collision>
"""


def load_pipe(path, origin):
    if path:
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)

        def to_xy(item):
            if isinstance(item, dict):
                return float(item["x"]), float(item["y"])
            return float(item[0]), float(item[1])

        vertices = [to_xy(p) for p in data["pipe"]]
    else:
        vertices = list(DEFAULT_PIPE)

    if len(vertices) < 2:
        raise ValueError("管线至少要有两个顶点")
    return [(x + origin[0], y + origin[1]) for x, y in vertices]


def fmt(values):
    return " ".join("%.6f" % v for v in values)


def build_model_sdf(name, vertices, radius, with_collision):
    parts = []
    parts.append('<?xml version="1.0"?>')
    parts.append('<sdf version="1.6">')
    parts.append('  <model name="%s">' % name)
    parts.append('    <static>true</static>')
    parts.append('    <link name="pipe_link">')

    for i, ((x0, y0), (x1, y1)) in enumerate(zip(vertices, vertices[1:])):
        dx, dy = x1 - x0, y1 - y0
        length = math.hypot(dx, dy)
        if length < 1e-6:
            continue
        # SDF 里圆柱默认沿 Z 轴，先绕 Y 轴转 90 度放平到 X 轴，再绕 Z 轴转到该段方向
        pose = fmt([(x0 + x1) / 2.0, (y0 + y1) / 2.0, radius,
                    0.0, math.pi / 2.0, math.atan2(dy, dx)])
        extra = "            <length>%.6f</length>\n" % length
        parts.append(VISUAL_TMPL.format(vname="visual_seg%d" % i, pose=pose,
                                        shape="cylinder", radius="%.6f" % radius, extra=extra))
        if with_collision:
            parts.append(COLLISION_TMPL.format(cname="collision_seg%d" % i, pose=pose,
                                               shape="cylinder", radius="%.6f" % radius,
                                               extra=extra))

    # 拐点处加球体，填掉两段圆柱之间的缺口
    for j, (x, y) in enumerate(vertices):
        pose = fmt([x, y, radius, 0.0, 0.0, 0.0])
        parts.append(VISUAL_TMPL.format(vname="visual_joint%d" % j, pose=pose,
                                        shape="sphere", radius="%.6f" % radius, extra=""))
        if with_collision:
            parts.append(COLLISION_TMPL.format(cname="collision_joint%d" % j, pose=pose,
                                               shape="sphere", radius="%.6f" % radius,
                                               extra=""))

    parts.append('    </link>')
    parts.append('  </model>')
    parts.append('</sdf>')
    return "\n".join(parts) + "\n"


FALLBACK_WORLD = """<?xml version="1.0" ?>
<sdf version="1.5">
  <world name="default">
    <physics type="ode">
      <gravity>0 0 -9.8066</gravity>
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>
    <include>
      <uri>model://sun</uri>
    </include>
    <include>
      <uri>model://ground_plane</uri>
    </include>
    <include>
      <uri>model://{model}</uri>
    </include>
  </world>
</sdf>
"""


def find_base_world(explicit):
    """优先用用户指定的世界，其次用云纵自带的基础世界。"""
    if explicit:
        return explicit if os.path.isfile(explicit) else None
    try:
        out = subprocess.check_output(["rospack", "find", "sunray_simulator"],
                                      stderr=subprocess.DEVNULL)
        path = os.path.join(out.decode().strip(), "worlds", "sunray_empty_world.world")
        if os.path.isfile(path):
            return path
    except Exception:
        pass
    return None


def build_world(base_world, model_name, extra_xml=""):
    if base_world:
        with open(base_world, "r", encoding="utf-8") as f:
            text = f.read()
        marker = "</world>"
        if marker not in text:
            raise ValueError("基础世界文件里找不到 </world>，无法插入管道模型")
        inject = ("    <!-- 注入的管道模型 -->\n"
                  "    <include>\n"
                  "      <uri>model://%s</uri>\n"
                  "    </include>\n\n" % model_name) + extra_xml
        return text.replace(marker, inject + marker, 1), base_world
    return FALLBACK_WORLD.format(model=model_name).replace(
        "  </world>", extra_xml + "  </world>", 1), "(内置模板)"


def point_at_fraction(vertices, frac):
    """按累计弧长取折线上的一点，frac 取 0 到 1。"""
    segs = []
    total = 0.0
    for a, b in zip(vertices, vertices[1:]):
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        segs.append((a, b, d))
        total += d
    if total <= 0:
        return vertices[0]
    target = frac * total
    acc = 0.0
    for a, b, d in segs:
        if acc + d >= target and d > 1e-9:
            t = (target - acc) / d
            return a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
        acc += d
    return vertices[-1]


OBSTACLE_TMPL = """    <model name="{name}">
      <static>true</static>
      <pose>{pose}</pose>
      <link name="link">
        <collision name="collision">
          <geometry>
            <cylinder>
              <radius>{radius}</radius>
              <length>{height}</length>
            </cylinder>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <cylinder>
              <radius>{radius}</radius>
              <length>{height}</length>
            </cylinder>
          </geometry>
          <material>
            <ambient>0.75 0.18 0.18 1</ambient>
            <diffuse>0.85 0.25 0.25 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
"""


def build_obstacles(vertices, count, radius, height, lateral, skip_start):
    """沿管道均匀摆几个障碍柱，返回世界文件的 XML 片段。"""
    if count <= 0:
        return ""
    total = sum(math.hypot(b[0] - a[0], b[1] - a[1])
                for a, b in zip(vertices, vertices[1:]))
    if total <= 0:
        return ""

    fractions = [(i + 1.0) / (count + 1.0) for i in range(count)]
    usable = [f for f in fractions if f * total >= skip_start]
    if not usable:
        return ""

    parts = ["    <!-- 沿管道摆放的避障测试障碍柱 -->\n"]
    for i, frac in enumerate(usable):
        x, y = point_at_fraction(vertices, frac)
        if lateral:
            # 用管道在该点的切线求法向，把障碍往侧面挪一点
            x1, y1 = point_at_fraction(vertices, min(1.0, frac + 0.01))
            x0, y0 = point_at_fraction(vertices, max(0.0, frac - 0.01))
            tx, ty = x1 - x0, y1 - y0
            norm = math.hypot(tx, ty)
            if norm > 1e-9:
                x += -ty / norm * lateral
                y += tx / norm * lateral
        parts.append(OBSTACLE_TMPL.format(
            name="obstacle_%d" % (i + 1),
            pose=fmt([x, y, height / 2.0, 0.0, 0.0, 0.0]),
            radius="%.6f" % radius,
            height="%.6f" % height))
        print("  障碍 %d: (%.2f, %.2f)，位于管道 %.0f%% 处，距起点 %.2f 米"
              % (i + 1, x, y, frac * 100, frac * total))
    return "".join(parts)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--pipe", help="管线 JSON 文件，不填用内置示例")
    parser.add_argument("--model-name", default="pipe_line")
    parser.add_argument("--model-root", default=os.path.expanduser("~/.gazebo/models"),
                        help="模型存放目录，默认 ~/.gazebo/models")
    parser.add_argument("--radius", type=float, default=0.05, help="管子半径，米，默认 0.05")
    parser.add_argument("--origin-x", type=float, default=0.0,
                        help="管道整体在 X 方向的偏移，默认 0（导航坐标与世界坐标一致）")
    parser.add_argument("--origin-y", type=float, default=0.0,
                        help="管道整体在 Y 方向的偏移，默认 0")
    parser.add_argument("--world-out", default=os.path.expanduser("~/sunray_pipe.world"),
                        help="输出的世界文件路径")
    parser.add_argument("--base-world", help="基础世界文件，默认自动用云纵的空世界")
    parser.add_argument("--obstacles", type=int, default=0,
                        help="沿管道摆几个障碍柱，默认 0")
    parser.add_argument("--obstacle-radius", type=float, default=0.15,
                        help="障碍柱半径，米，默认 0.15")
    parser.add_argument("--obstacle-height", type=float, default=1.5,
                        help="障碍柱高度，米，默认 1.5，必须高于飞行高度才挡得住")
    parser.add_argument("--obstacle-offset", type=float, default=0.0,
                        help="障碍柱相对管道中心线的横向偏移，米，默认 0 正好压在线路上")
    parser.add_argument("--obstacle-skip-start", type=float, default=1.0,
                        help="距管道起点多少米内不放障碍，避免影响起飞，默认 1.0")
    parser.add_argument("--no-world", action="store_true", help="只生成模型，不生成世界文件")
    parser.add_argument("--no-collision", action="store_true", help="不给管道加碰撞体")
    parser.add_argument("--dry-run", action="store_true", help="只打印信息，不写文件")
    args = parser.parse_args()

    vertices = load_pipe(args.pipe, (args.origin_x, args.origin_y))
    total_len = sum(math.hypot(b[0] - a[0], b[1] - a[1])
                    for a, b in zip(vertices, vertices[1:]))

    print("管线顶点 %d 个，总长 %.2f 米，管半径 %.3f 米" % (len(vertices), total_len, args.radius))
    print("原点偏移 (%.1f, %.1f)，也就是管道会放在无人机出生点周围" % (args.origin_x, args.origin_y))
    for i, (x, y) in enumerate(vertices):
        print("  顶点 %d: (%.2f, %.2f)" % (i + 1, x, y))

    model_dir = os.path.join(args.model_root, args.model_name)
    sdf = build_model_sdf(args.model_name, vertices, args.radius, not args.no_collision)
    config = MODEL_CONFIG.format(name=args.model_name)

    obstacles_xml = build_obstacles(vertices, args.obstacles, args.obstacle_radius,
                                    args.obstacle_height, args.obstacle_offset,
                                    args.obstacle_skip_start)

    # 写文件之前先自己校验一遍 XML，避免生成一个 Gazebo 读不了的文件
    try:
        ET.fromstring(sdf)
    except ET.ParseError as exc:
        print("生成的模型 SDF 不是合法 XML: %s" % exc)
        return 1
    print("模型 SDF 校验通过（%d 字节）" % len(sdf))

    world_text = world_src = None
    if not args.no_world:
        base = find_base_world(args.base_world)
        world_text, world_src = build_world(base, args.model_name, obstacles_xml)

    if args.dry_run:
        print("\n模型目录: %s" % model_dir)
        print("世界文件: %s" % args.world_out)
        print("干跑模式，未写任何文件。")
        return 0

    os.makedirs(model_dir, exist_ok=True)
    with open(os.path.join(model_dir, "model.sdf"), "w", encoding="utf-8") as f:
        f.write(sdf)
    with open(os.path.join(model_dir, "model.config"), "w", encoding="utf-8") as f:
        f.write(config)
    print("\n已生成模型: %s" % model_dir)

    if world_text:
        with open(args.world_out, "w", encoding="utf-8") as f:
            f.write(world_text)
        print("已生成世界文件: %s（基于 %s）" % (args.world_out, world_src))
        print("\n启动仿真时用这条命令指定世界文件：")
        print("  roslaunch sunray_simulator sunray_sim_1uav.launch world:=%s" % args.world_out)

    return 0


if __name__ == "__main__":
    sys.exit(main())
