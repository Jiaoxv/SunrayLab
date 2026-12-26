#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
把一次飞行的数据画成两张可直接放进报告/PPT 的 SVG 图：
    1) *_trajectory.svg  俯视轨迹 vs 管线（含障碍柱、起终点、比例尺）
    2) *_error.svg       横向偏差随时间变化曲线（含均值线与最大偏差标注）

纯标准库实现，不需要 matplotlib；SVG 是矢量图，PowerPoint 可直接插入并无损放大。

用法：
    python3 make_figures.py --csv ~/avoid_inf012_track_error.csv --waypoints ~/Desktop/multi.json
    python3 make_figures.py --csv x.csv --waypoints multi.json --world ~/sunray_pipe.world --title "inflation 0.12"
"""

import argparse
import csv
import json
import math
import os
import sys
import xml.etree.ElementTree as ET

DEFAULT_PIPE = [[0.5, 0.0], [2.0, 0.0], [2.0, 1.5], [4.0, 1.5], [4.0, 0.0], [5.0, 0.0]]


# ---------- 数据读取 ----------

def load_csv(path, min_height=0.3):
    rows = []
    with open(path, "r", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            try:
                row = {"t": float(r["time"]), "x": float(r["x"]), "y": float(r["y"]),
                       "z": float(r["z"]), "err": float(r.get("cross_track_error") or 0.0)}
            except (KeyError, TypeError, ValueError):
                continue
            if row["z"] >= min_height:
                rows.append(row)
    rows.sort(key=lambda r: r["t"])
    return rows


def load_pipe(path):
    if not path:
        return list(DEFAULT_PIPE), []
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)

    def xy(item):
        return (float(item["x"]), float(item["y"])) if isinstance(item, dict) else (float(item[0]), float(item[1]))

    return [xy(p) for p in data["pipe"]], [xy(p) for p in data.get("leaks") or []]


def load_obstacles(world_path):
    """从 Gazebo 世界文件里读障碍柱（model 名字含 obstacle）。"""
    if not world_path or not os.path.isfile(world_path):
        return []
    try:
        root = ET.parse(world_path).getroot()
    except ET.ParseError as exc:
        print("世界文件解析失败（%s），跳过障碍物标注：%s" % (world_path, exc))
        return []
    out = []
    for model in root.iter("model"):
        name = model.get("name") or ""
        if "obstacle" not in name.lower():
            continue
        pose = model.find("pose")
        if pose is None or not pose.text:
            continue
        vals = [float(v) for v in pose.text.split()]
        radius_el = model.find(".//cylinder/radius")
        length_el = model.find(".//cylinder/length")
        out.append({
            "name": name,
            "x": vals[0], "y": vals[1],
            "r": float(radius_el.text) if radius_el is not None else 0.15,
            "h": float(length_el.text) if length_el is not None else 1.5,
        })
    return out


# ---------- 坐标系 ----------

class Frame(object):
    """数据坐标 → SVG 像素坐标，x/y 等比例。"""

    def __init__(self, xmin, xmax, ymin, ymax, left, top, width, height):
        self.xmin, self.ymax = xmin, ymax
        sx = width / max(1e-9, (xmax - xmin))
        sy = height / max(1e-9, (ymax - ymin))
        self.scale = min(sx, sy)
        self.ox = left + (width - (xmax - xmin) * self.scale) / 2.0
        self.oy = top + (height - (ymax - ymin) * self.scale) / 2.0

    def px(self, x):
        return self.ox + (x - self.xmin) * self.scale

    def py_of(self, y):
        return self.oy + (self.ymax - y) * self.scale


def nice_ticks(lo, hi, count=6):
    if hi - lo < 1e-9:
        return [lo]
    raw = (hi - lo) / float(count)
    mag = 10 ** math.floor(math.log10(raw))
    for m in (1, 2, 2.5, 5, 10):
        step = m * mag
        if step >= raw:
            break
    start = math.floor(lo / step) * step
    ticks = []
    v = start
    while v <= hi + 1e-9:
        if v >= lo - 1e-9:
            ticks.append(round(v, 6))
        v += step
    return ticks


def esc(s):
    return (str(s).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;"))


# ---------- 图 3：三维视图（P10 用） ----------

COS30 = math.cos(math.radians(30))
SIN30 = 0.5


def iso(x, y, z):
    """等轴测投影：返回未缩放的屏幕坐标。"""
    return ((x - y) * COS30, (x + y) * SIN30 - z)


def fit_iso(points, left, top, width, height):
    """把投影后的点集等比缩放进画布，返回 (scale, ox, oy)。"""
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    spanx = max(1e-6, max(xs) - min(xs))
    spany = max(1e-6, max(ys) - min(ys))
    scale = min(width / spanx, height / spany)
    ox = left + (width - spanx * scale) / 2.0 - min(xs) * scale
    oy = top + (height - spany * scale) / 2.0 - min(ys) * scale
    return scale, ox, oy


def fig_trajectory3d(rows, pipe, leaks, obstacles, title, out_path, pipe_radius=0.05):
    W, H = 1200, 860
    left, right, top, bottom = 90, 70, 80, 90

    # 抽稀轨迹，避免上千个线段拖慢渲染（同时保证形状不失真）
    step = max(1, len(rows) // 300)
    traj = [rows[i] for i in range(0, len(rows), step)]
    if traj[-1] is not rows[-1]:
        traj.append(rows[-1])

    zs = [r["z"] for r in traj]
    zmax = max(zs + [o["h"] for o in obstacles] + [1.0])
    xmin = min([r["x"] for r in traj] + [p[0] for p in pipe]) - 0.4
    xmax = max([r["x"] for r in traj] + [p[0] for p in pipe]) + 0.4
    ymin = min([r["y"] for r in traj] + [p[1] for p in pipe]) - 0.4
    ymax = max([r["y"] for r in traj] + [p[1] for p in pipe]) + 0.4

    # 收集所有投影点用于求缩放
    probe = [iso(xmin, ymin, 0), iso(xmax, ymax, 0), iso(xmin, ymin, zmax), iso(xmax, ymax, zmax)]
    for o in obstacles:
        probe += [iso(o["x"], o["y"], 0), iso(o["x"], o["y"], o["h"])]
    scale, ox, oy = fit_iso(probe, left, top, W - left - right, H - top - bottom)

    def P(x, y, z):
        sx, sy = iso(x, y, z)
        return (ox + sx * scale, oy + sy * scale)

    e = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d">' % (W, H, W, H),
         '<rect width="%d" height="%d" fill="#ffffff"/>' % (W, H),
         '<text x="%d" y="38" font-family="sans-serif" font-size="26" font-weight="bold" text-anchor="middle" fill="#111">%s</text>'
         % (W // 2, esc(title or "避障飞行三维视图")),
         '<text x="%d" y="62" font-family="sans-serif" font-size="15" text-anchor="middle" fill="#666">'
         '等轴测投影 · 飞行高度约 %.2f m · 障碍柱高 %s</text>'
         % (W // 2, sum(zs) / len(zs), ("%.2f m" % obstacles[0]["h"]) if obstacles else "无")]

    drawables = []  # (depth, svg)

    # 地面网格
    grid = []
    gx = math.floor(xmin * 2) / 2.0
    while gx <= xmax:
        a, b = P(gx, ymin, 0), P(gx, ymax, 0)
        grid.append('<line data-role="ground" x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="#eeeeee"/>' % (a + b))
        gx += 0.5
    gy = math.floor(ymin * 2) / 2.0
    while gy <= ymax:
        a, b = P(xmin, gy, 0), P(xmax, gy, 0)
        grid.append('<line data-role="ground" x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="#eeeeee"/>' % (a + b))
        gy += 0.5

    # 管线（按段画成管子）
    for (ax, ay), (bx, by) in zip(pipe, pipe[1:]):
        a, b = P(ax, ay, pipe_radius), P(bx, by, pipe_radius)
        depth = (ax + ay + bx + by) / 2.0
        drawables.append((depth, '<line data-role="pipe3d" x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="#b71c1c" '
                                 'stroke-width="%.1f" stroke-linecap="round"/>'
                          % (a[0], a[1], b[0], b[1], max(3.0, 2 * pipe_radius * scale))))

    # 障碍柱
    for i, o in enumerate(obstacles):
        base, tip = P(o["x"], o["y"], 0), P(o["x"], o["y"], o["h"])
        depth = o["x"] + o["y"] - 0.001
        rw = max(4.0, 2 * o["r"] * scale)
        drawables.append((depth,
                          '<line data-role="pillar" data-name="%s" x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="#c62828" '
                          'stroke-opacity="0.55" stroke-width="%.1f"/>' % (esc(o["name"]), base[0], base[1], tip[0], tip[1], rw)))
        drawables.append((depth,
                          '<ellipse data-role="pillar-top" cx="%.1f" cy="%.1f" rx="%.1f" ry="%.1f" fill="#c62828" '
                          'fill-opacity="0.55" stroke="#8e0000"/>' % (tip[0], tip[1], rw / 2.0, rw / 2.0 * SIN30)))

    # 高度参考竖线（每 1/8 抽一根，帮助判断高度）
    k = max(1, len(traj) // 8)
    for i in range(0, len(traj), k):
        r = traj[i]
        a, b = P(r["x"], r["y"], r["z"]), P(r["x"], r["y"], 0)
        drawables.append((r["x"] + r["y"] - 0.0005,
                          '<line data-role="drop" x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="#cfd8dc"/>'
                          % (a[0], a[1], b[0], b[1])))

    # 轨迹（按段参与深度排序，才能被柱子正确遮挡）
    for r1, r2 in zip(traj, traj[1:]):
        a, b = P(r1["x"], r1["y"], r1["z"]), P(r2["x"], r2["y"], r2["z"])
        depth = (r1["x"] + r1["y"] + r2["x"] + r2["y"]) / 2.0
        drawables.append((depth, '<line data-role="flight3d" x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="#1565c0" '
                                 'stroke-width="2.6" stroke-linecap="round"/>' % (a[0], a[1], b[0], b[1])))

    # 起终点
    if traj:
        s, t = P(traj[0]["x"], traj[0]["y"], traj[0]["z"]), P(traj[-1]["x"], traj[-1]["y"], traj[-1]["z"])
        drawables.append((traj[0]["x"] + traj[0]["y"] + 1,
                          '<circle data-role="start" cx="%.1f" cy="%.1f" r="7" fill="#2e7d32"/>' % s))
        drawables.append((traj[-1]["x"] + traj[-1]["y"] + 1,
                          '<rect data-role="end" x="%.1f" y="%.1f" width="13" height="13" fill="#111"/>' % (t[0] - 6.5, t[1] - 6.5)))

    e += grid
    e += [s for _, s in sorted(drawables, key=lambda d: d[0])]

    # 坐标轴
    o0 = P(0, 0, 0)
    axes = [("x", P(1, 0, 0)), ("y", P(0, 1, 0)), ("z", P(0, 0, 1))]
    for name, p in axes:
        e.append('<line data-role="axis" x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="#37474f" stroke-width="2"/>'
                 % (o0[0], o0[1], p[0], p[1]))
        e.append('<text x="%.1f" y="%.1f" font-family="sans-serif" font-size="14" fill="#37474f">%s</text>'
                 % (p[0] + 6, p[1] + 4, name))

    # 图例
    lx, ly = left, top - 6
    e.append('<rect x="%.1f" y="%.1f" width="196" height="112" fill="#fff" fill-opacity="0.92" stroke="#ddd"/>' % (lx, ly))
    legend = [("#1565c0", "实际飞行轨迹", 3), ("#b71c1c", "管线（直径 10 cm）", 4),
              ("#c62828", "障碍柱", 7), ("#cfd8dc", "高度参考线", 1)]
    for i, (color, label, w) in enumerate(legend):
        yy = ly + 24 + i * 24
        e.append('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="%s" stroke-width="%d"/>'
                 % (lx + 12, yy - 4, lx + 52, yy - 4, color, w))
        e.append('<text x="%.1f" y="%.1f" font-family="sans-serif" font-size="14" fill="#333">%s</text>'
                 % (lx + 60, yy, esc(label)))

    e.append('</svg>')
    with open(out_path, "w", encoding="utf-8") as f:
        f.write("\n".join(e))
    return out_path


# ---------- 图 1：轨迹 ----------

def fig_trajectory(rows, pipe, leaks, obstacles, title, out_path):
    W, H = 1200, 820
    left, right, top, bottom = 100, 60, 70, 110
    pw, ph = W - left - right, H - top - bottom

    xs = [r["x"] for r in rows] + [p[0] for p in pipe] + [o["x"] for o in obstacles]
    ys = [r["y"] for r in rows] + [p[1] for p in pipe] + [o["y"] for o in obstacles]
    xmin, xmax = min(xs) - 0.4, max(xs) + 0.4
    ymin, ymax = min(ys) - 0.4, max(ys) + 0.4

    fr = Frame(xmin, xmax, ymin, ymax, left, top, pw, ph)

    e = []
    e.append('<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d">' % (W, H, W, H))
    e.append('<rect width="%d" height="%d" fill="#ffffff"/>' % (W, H))
    e.append('<text x="%d" y="36" font-family="sans-serif" font-size="26" font-weight="bold" text-anchor="middle" fill="#111">%s</text>'
             % (W // 2, esc(title or "飞行轨迹 vs 管线中心线")))
    e.append('<text x="%d" y="60" font-family="sans-serif" font-size="15" text-anchor="middle" fill="#666">'
             '俯视图 · 等比例 · 采样 %d 点</text>' % (W // 2, len(rows)))

    # 网格 + 刻度
    for t in nice_ticks(xmin, xmax):
        x = fr.px(t)
        e.append('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="#eee"/>' % (x, top, x, top + ph))
        e.append('<text x="%.1f" y="%.1f" font-family="sans-serif" font-size="13" text-anchor="middle" fill="#888">%g</text>'
                 % (x, top + ph + 22, t))
    for t in nice_ticks(ymin, ymax):
        y = fr.py_of(t)
        e.append('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="#eee"/>' % (left, y, left + pw, y))
        e.append('<text x="%.1f" y="%.1f" font-family="sans-serif" font-size="13" text-anchor="end" fill="#888">%g</text>'
                 % (left - 10, y + 4, t))
    e.append('<rect x="%d" y="%d" width="%d" height="%d" fill="none" stroke="#bbb"/>' % (left, top, pw, ph))
    e.append('<text x="%d" y="%d" font-family="sans-serif" font-size="15" text-anchor="middle" fill="#555">x (m)</text>'
             % (left + pw // 2, H - 62))
    e.append('<text x="26" y="%d" font-family="sans-serif" font-size="15" text-anchor="middle" fill="#555" '
             'transform="rotate(-90 26 %d)">y (m)</text>' % (top + ph // 2, top + ph // 2))

    # 管线
    pts = " ".join("%.1f,%.1f" % (fr.px(px), fr.py_of(py)) for px, py in pipe)
    e.append('<polyline data-role="pipe" points="%s" fill="none" stroke="#d33" stroke-width="3" stroke-dasharray="9,6"/>' % pts)
    for i, (px, py) in enumerate(pipe):
        e.append('<circle data-role="vertex" cx="%.1f" cy="%.1f" r="4.5" fill="#d33"/>' % (fr.px(px), fr.py_of(py)))
        e.append('<text x="%.1f" y="%.1f" font-family="sans-serif" font-size="12" fill="#b22">P%d</text>'
                 % (fr.px(px) + 7, fr.py_of(py) - 7, i + 1))

    # 障碍柱（用 fill + fill-opacity，不用 rgba()，否则 PowerPoint 导入可能变黑块）
    for i, o in enumerate(obstacles):
        e.append('<circle data-role="obstacle" cx="%.1f" cy="%.1f" r="%.1f" fill="#c81e1e" fill-opacity="0.30" stroke="#c11" stroke-width="1.5"/>'
                 % (fr.px(o["x"]), fr.py_of(o["y"]), max(2.0, o["r"] * fr.scale)))
        e.append('<text x="%.1f" y="%.1f" font-family="sans-serif" font-size="12" fill="#c11" text-anchor="middle">柱%d</text>'
                 % (fr.px(o["x"]), fr.py_of(o["y"]) - 8 - o["r"] * fr.scale, i + 1))

    # 泄漏点
    for i, (lx, ly) in enumerate(leaks):
        cx, cy = fr.px(lx), fr.py_of(ly)
        e.append('<polygon data-role="leak" points="%.1f,%.1f %.1f,%.1f %.1f,%.1f %.1f,%.1f" fill="#f60" stroke="#b30"/>'
                 % (cx, cy - 7, cx + 7, cy, cx, cy + 7, cx - 7, cy))
        e.append('<text x="%.1f" y="%.1f" font-family="sans-serif" font-size="12" fill="#b30">泄漏%d</text>'
                 % (cx + 10, cy + 4, i + 1))

    # 轨迹
    tpts = " ".join("%.1f,%.1f" % (fr.px(r["x"]), fr.py_of(r["y"])) for r in rows)
    e.append('<polyline data-role="flight" points="%s" fill="none" stroke="#1565c0" stroke-width="2.4" stroke-linejoin="round"/>' % tpts)

    # 起终点
    if rows:
        sx, sy = fr.px(rows[0]["x"]), fr.py_of(rows[0]["y"])
        ex, ey = fr.px(rows[-1]["x"]), fr.py_of(rows[-1]["y"])
        e.append('<circle data-role="start" cx="%.1f" cy="%.1f" r="7" fill="#2e7d32"/>' % (sx, sy))
        e.append('<text x="%.1f" y="%.1f" font-family="sans-serif" font-size="13" fill="#1b5e20">起飞</text>' % (sx + 10, sy - 10))
        e.append('<rect data-role="end" x="%.1f" y="%.1f" width="13" height="13" fill="#111"/>' % (ex - 6.5, ey - 6.5))
        e.append('<text x="%.1f" y="%.1f" font-family="sans-serif" font-size="13" fill="#111">结束</text>' % (ex + 12, ey + 16))

    # 比例尺（1 m）
    bar = fr.scale
    bx, by = left + pw - bar - 30, top + ph - 26
    e.append('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="#333" stroke-width="3"/>' % (bx, by, bx + bar, by))
    e.append('<text x="%.1f" y="%.1f" font-family="sans-serif" font-size="13" text-anchor="middle" fill="#333">1 m</text>' % (bx + bar / 2, by - 8))

    # 图例
    lx, ly = left + 14, top + 18
    e.append('<rect x="%.1f" y="%.1f" width="212" height="96" fill="#fff" stroke="#ddd"/>' % (lx, ly))
    items = [("#1565c0", "实际飞行轨迹"), ("#d33", "管线中心线")]
    for i, (color, label) in enumerate(items):
        yy = ly + 24 + i * 24
        e.append('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="%s" stroke-width="3"/>' % (lx + 12, yy - 4, lx + 52, yy - 4, color))
        e.append('<text x="%.1f" y="%.1f" font-family="sans-serif" font-size="14" fill="#333">%s</text>' % (lx + 60, yy, esc(label)))
    if obstacles:
        e.append('<circle cx="%.1f" cy="%.1f" r="7" fill="#c81e1e" fill-opacity="0.30" stroke="#c11"/>' % (lx + 32, ly + 72))
        e.append('<text x="%.1f" y="%.1f" font-family="sans-serif" font-size="14" fill="#333">障碍柱（真实半径）</text>' % (lx + 60, ly + 77))

    e.append('</svg>')
    with open(out_path, "w", encoding="utf-8") as f:
        f.write("\n".join(e))
    return out_path


# ---------- 图 2：偏差曲线 ----------

def fig_error(rows, title, out_path, threshold=0.25):
    W, H = 1200, 620
    left, right, top, bottom = 100, 60, 70, 90
    pw, ph = W - left - right, H - top - bottom

    t0 = rows[0]["t"]
    ts = [r["t"] - t0 for r in rows]
    errs = [r["err"] for r in rows]
    emax, emean = max(errs), sum(errs) / len(errs)
    ymax = max(emax * 1.25, threshold * 1.5, 0.1)

    def px(t):
        return left + t / max(1e-9, ts[-1]) * pw

    def py(v):
        return top + ph - v / ymax * ph

    e = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d">' % (W, H, W, H),
         '<rect width="%d" height="%d" fill="#ffffff"/>' % (W, H),
         '<text x="%d" y="36" font-family="sans-serif" font-size="26" font-weight="bold" text-anchor="middle" fill="#111">%s</text>'
         % (W // 2, esc(title or "横向偏差随时间变化")),
         '<text x="%d" y="60" font-family="sans-serif" font-size="15" text-anchor="middle" fill="#666">'
         '平均 %.3f m · 最大 %.3f m · 绕障判据 %.2f m</text>' % (W // 2, emean, emax, threshold)]

    for t in nice_ticks(0, ts[-1] or 1):
        x = px(t)
        e.append('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="#eee"/>' % (x, top, x, top + ph))
        e.append('<text x="%.1f" y="%.1f" font-family="sans-serif" font-size="13" text-anchor="middle" fill="#888">%g</text>'
                 % (x, top + ph + 22, t))
    for v in nice_ticks(0, ymax):
        y = py(v)
        e.append('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="#eee"/>' % (left, y, left + pw, y))
        e.append('<text x="%.1f" y="%.1f" font-family="sans-serif" font-size="13" text-anchor="end" fill="#888">%.2f</text>'
                 % (left - 10, y + 4, v))
    e.append('<rect x="%d" y="%d" width="%d" height="%d" fill="none" stroke="#bbb"/>' % (left, top, pw, ph))
    e.append('<text x="%d" y="%d" font-family="sans-serif" font-size="15" text-anchor="middle" fill="#555">时间 (s)</text>'
             % (left + pw // 2, H - 30))
    e.append('<text x="26" y="%d" font-family="sans-serif" font-size="15" text-anchor="middle" fill="#555" '
             'transform="rotate(-90 26 %d)">横向偏差 (m)</text>' % (top + ph // 2, top + ph // 2))

    # 判据线
    yth = py(threshold)
    e.append('<line data-role="threshold" x1="%d" y1="%.1f" x2="%d" y2="%.1f" stroke="#e67e22" stroke-width="2" stroke-dasharray="8,5"/>'
             % (left, yth, left + pw, yth))
    e.append('<text x="%d" y="%.1f" font-family="sans-serif" font-size="13" fill="#e67e22">绕障判据 %.2f m</text>'
             % (left + pw - 150, yth - 8, threshold))

    # 均值线
    ym = py(emean)
    e.append('<line data-role="mean" x1="%d" y1="%.1f" x2="%d" y2="%.1f" stroke="#2e7d32" stroke-width="2" stroke-dasharray="6,4"/>'
             % (left, ym, left + pw, ym))
    e.append('<text x="%d" y="%.1f" font-family="sans-serif" font-size="13" fill="#2e7d32">均值 %.3f m</text>'
             % (left + 8, ym - 8, emean))

    pts = " ".join("%.1f,%.1f" % (px(t), py(v)) for t, v in zip(ts, errs))
    e.append('<polyline data-role="error" points="%s" fill="none" stroke="#1565c0" stroke-width="2"/>' % pts)

    # 最大偏差标注
    i = errs.index(emax)
    e.append('<circle data-role="max" cx="%.1f" cy="%.1f" r="6" fill="#c62828"/>' % (px(ts[i]), py(emax)))
    e.append('<text x="%.1f" y="%.1f" font-family="sans-serif" font-size="14" font-weight="bold" fill="#c62828">最大 %.3f m</text>'
             % (px(ts[i]) + 12, py(emax) - 10, emax))

    e.append('</svg>')
    with open(out_path, "w", encoding="utf-8") as f:
        f.write("\n".join(e))
    return out_path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", required=True)
    ap.add_argument("--waypoints")
    ap.add_argument("--world", help="Gazebo 世界文件，用于标注障碍柱真实位置")
    ap.add_argument("--out-prefix", help="输出前缀，默认与 CSV 同目录同名")
    ap.add_argument("--title", default="")
    ap.add_argument("--min-height", type=float, default=0.3)
    ap.add_argument("--avoid-threshold", type=float, default=0.25)
    ap.add_argument("--view", choices=["2d", "3d", "both"], default="2d",
                    help="出哪种图：2d=俯视轨迹+偏差曲线（默认），3d=避障三维视图，both=三张都出")
    args = ap.parse_args()

    if not os.path.isfile(args.csv):
        print("找不到 CSV：%s" % args.csv)
        return 1
    rows = load_csv(args.csv, args.min_height)
    if len(rows) < 10:
        print("有效样本不足（%d），先跑 check_coverage.py 确认数据有效。" % len(rows))
        return 1

    pipe, leaks = load_pipe(args.waypoints)
    obstacles = load_obstacles(args.world)
    prefix = args.out_prefix or os.path.splitext(args.csv)[0]

    p1 = fig_trajectory(rows, pipe, leaks, obstacles, args.title, prefix + "_trajectory.svg")
    p2 = fig_error(rows, args.title, prefix + "_error.svg", args.avoid_threshold)
    print("已写出：")
    print("  %s  （轨迹图，含 %d 个障碍柱）" % (p1, len(obstacles)))
    print("  %s" % p2)
    if args.view in ("3d", "both"):
        p3 = fig_trajectory3d(rows, pipe, leaks, obstacles, args.title, prefix + "_3d.svg")
        print("  %s  （三维视图，PPT 的 P10 用这张）" % p3)
    if not obstacles:
        print("提示：没读到障碍柱，加 --world ~/sunray_pipe.world 会把柱子画上去。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
