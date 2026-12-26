"""Blender 4.2 headless builder for the Lyon Vaise 300 m block.

Usage:
  blender.exe -b --factory-startup --python blender/build_city.py -- \
      --city data/processed/city_local.json --net data/processed/network_synthetic.json \
      --blend blender/City.blend --glb blender/City.glb --previews blender/previews [--no-render]

Reads ONLY the pre-processed local-metre JSON (no GIS libraries needed in bpy).
All transforms: Blender X=local East, Y=local North, Z=Up (metres).
"""
import argparse
import json
import math
import os
import random
import sys
import time

import bpy
import bmesh
from mathutils import Vector, geometry

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def parse_args():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("--city", default=os.path.join(ROOT, "data", "processed", "city_local.json"))
    ap.add_argument("--net", default=os.path.join(ROOT, "data", "processed", "network_synthetic.json"))
    ap.add_argument("--blend", default=os.path.join(ROOT, "blender", "City.blend"))
    ap.add_argument("--glb", default=os.path.join(ROOT, "blender", "City.glb"))
    ap.add_argument("--previews", default=os.path.join(ROOT, "blender", "previews"))
    ap.add_argument("--no-render", action="store_true")
    return ap.parse_args(argv)


# ------------------------------------------------------------------ materials
MATS = {}


def mat(name, color, rough=0.8, metal=0.0, alpha=1.0, emission=None):
    if name in MATS:
        return name
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    bsdf = m.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (*color, 1.0)
    bsdf.inputs["Roughness"].default_value = rough
    bsdf.inputs["Metallic"].default_value = metal
    if alpha < 1.0:
        bsdf.inputs["Alpha"].default_value = alpha
        m.blend_method = "BLEND"
    if emission is not None:
        bsdf.inputs["Emission Color"].default_value = (*emission[0], 1.0)
        bsdf.inputs["Emission Strength"].default_value = emission[1]
    MATS[name] = m
    return name


def define_materials():
    mat("wall_residential", (0.83, 0.68, 0.52), 0.88)
    mat("wall_residential_ochre", (0.80, 0.58, 0.40), 0.88)
    mat("wall_residential_rose", (0.78, 0.60, 0.55), 0.88)
    mat("wall_commercial", (0.66, 0.72, 0.78), 0.82)
    mat("wall_other", (0.68, 0.68, 0.66), 0.9)
    mat("roof_zinc", (0.36, 0.40, 0.46), 0.55, 0.35)
    mat("roof_terracotta", (0.52, 0.27, 0.18), 0.85)
    mat("roof_flat", (0.52, 0.52, 0.50), 0.92)
    mat("trim_concrete", (0.58, 0.57, 0.54), 0.92)
    mat("window_glass", (0.06, 0.10, 0.16), 0.12, 0.55)
    mat("window_frame", (0.88, 0.88, 0.86), 0.6)
    mat("door", (0.16, 0.14, 0.12), 0.7)
    mat("balcony_metal", (0.13, 0.14, 0.16), 0.5, 0.5)
    mat("ac_unit", (0.82, 0.83, 0.84), 0.6, 0.2)
    mat("ground_grass", (0.36, 0.46, 0.26), 0.95)
    mat("ground_water", (0.07, 0.21, 0.29), 0.12, 0.1)
    mat("road_asphalt", (0.20, 0.21, 0.23), 0.92)
    mat("road_sidewalk", (0.58, 0.57, 0.54), 0.92)
    mat("road_path", (0.62, 0.56, 0.46), 0.95)
    mat("veg_lawn", (0.33, 0.48, 0.26), 0.95)
    mat("tree_trunk", (0.25, 0.18, 0.12), 0.9)
    mat("tree_crown", (0.20, 0.38, 0.16), 0.9)
    mat("pipe_gas_yellow", (1.0, 0.70, 0.03), 0.45, 0.25)
    mat("valve_red", (0.72, 0.08, 0.07), 0.5, 0.3)
    mat("metal_grey", (0.55, 0.57, 0.60), 0.45, 0.6)
    mat("meter_box", (0.86, 0.86, 0.82), 0.6)
    mat("grdf_orange", (0.95, 0.42, 0.02), 0.7)


# ------------------------------------------------------------------ mesh builder
class MB:
    """Accumulates polygons with per-face material; emits one Blender mesh object."""

    def __init__(self, name, mats):
        self.name = name
        self.verts = []
        self.faces = []
        self.fmat = []
        self.mats = list(mats)
        self.midx = {m: i for i, m in enumerate(self.mats)}

    def add_poly(self, pts, m, flip=False):
        base = len(self.verts)
        self.verts.extend([tuple(p) for p in pts])
        idx = list(range(base, base + len(pts)))
        if flip:
            idx = idx[::-1]
        self.faces.append(tuple(idx))
        self.fmat.append(self.midx[m])

    def add_quad(self, a, b, c, d, m):
        self.add_poly([a, b, c, d], m)

    def add_box(self, center, half, m, rot=0.0, mats=None):
        """Axis box rotated by rot about Z. half=(hx,hy,hz). mats: dict face->mat optional."""
        cx, cy, cz = center
        hx, hy, hz = half
        cs, sn = math.cos(rot), math.sin(rot)
        local = [(-hx, -hy, -hz), (hx, -hy, -hz), (hx, hy, -hz), (-hx, hy, -hz),
                 (-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz)]
        pts = [(cx + x * cs - y * sn, cy + x * sn + y * cs, cz + z) for x, y, z in local]
        mm = mats or {}
        self.add_poly([pts[0], pts[3], pts[2], pts[1]], mm.get("bottom", m))
        self.add_poly([pts[4], pts[5], pts[6], pts[7]], mm.get("top", m))
        self.add_poly([pts[0], pts[1], pts[5], pts[4]], mm.get("front", m))
        self.add_poly([pts[1], pts[2], pts[6], pts[5]], mm.get("right", m))
        self.add_poly([pts[2], pts[3], pts[7], pts[6]], mm.get("back", m))
        self.add_poly([pts[3], pts[0], pts[4], pts[7]], mm.get("left", m))

    def add_cyl(self, p1, p2, r, m, seg=10, caps=True, r2=None):
        p1 = Vector(p1); p2 = Vector(p2)
        ax = p2 - p1
        L = ax.length
        if L < 1e-6:
            return
        z = ax / L
        ref = Vector((0, 0, 1)) if abs(z.z) < 0.95 else Vector((1, 0, 0))
        x = z.cross(ref).normalized()
        y = z.cross(x).normalized()
        r2 = r if r2 is None else r2
        ring1 = []; ring2 = []
        base = len(self.verts)
        for i in range(seg):
            a = 2 * math.pi * i / seg
            d = x * math.cos(a) + y * math.sin(a)
            ring1.append(tuple(p1 + d * r)); ring2.append(tuple(p2 + d * r2))
        self.verts.extend(ring1); self.verts.extend(ring2)
        for i in range(seg):
            j = (i + 1) % seg
            self.faces.append((base + i, base + j, base + seg + j, base + seg + i))
            self.fmat.append(self.midx[m])
        if caps:
            self.faces.append(tuple(base + i for i in range(seg - 1, -1, -1)))
            self.fmat.append(self.midx[m])
            self.faces.append(tuple(base + seg + i for i in range(seg)))
            self.fmat.append(self.midx[m])

    def add_sphere(self, c, r, m, seg=8, rings=5, scale=(1, 1, 1)):
        cx, cy, cz = c
        base = len(self.verts)
        for j in range(rings + 1):
            th = math.pi * j / rings
            for i in range(seg):
                ph = 2 * math.pi * i / seg
                self.verts.append((cx + r * scale[0] * math.sin(th) * math.cos(ph),
                                   cy + r * scale[1] * math.sin(th) * math.sin(ph),
                                   cz + r * scale[2] * math.cos(th)))
        for j in range(rings):
            for i in range(seg):
                i2 = (i + 1) % seg
                a = base + j * seg + i; b = base + j * seg + i2
                c2 = base + (j + 1) * seg + i2; d = base + (j + 1) * seg + i
                self.faces.append((a, b, c2, d)); self.fmat.append(self.midx[m])

    def add_prism(self, ring, z0, z1, wall_m, cap_m):
        """Extrude CCW ring (list of (x,y)) from z0 to z1; walls + top cap (+ bottom)."""
        n = len(ring)
        self.verts_ring = ring
        for i in range(n):
            ax, ay = ring[i]; bx, by = ring[(i + 1) % n]
            # outward normal for CCW ring viewed from +Z is (dy, -dx)
            self.add_poly([(ax, ay, z0), (bx, by, z0), (bx, by, z1), (ax, ay, z1)], wall_m)
        # caps via tessellation (handles concave rings)
        tris = geometry.tessellate_polygon([[Vector((x, y, z1)) for x, y in ring]])
        # tessellate_polygon returns triangles referencing concatenated input indices
        for t in tris:
            p = [ring[i] for i in t]
            # ensure CCW in XY for upward normal
            area = (p[1][0] - p[0][0]) * (p[2][1] - p[0][1]) - (p[2][0] - p[0][0]) * (p[1][1] - p[0][1])
            q = [(x, y, z1) for x, y in (p if area > 0 else [p[0], p[2], p[1]])]
            self.add_poly(q, cap_m)
        # bottom (for completeness, visible from below)
        for t in tris:
            p = [ring[i] for i in t]
            area = (p[1][0] - p[0][0]) * (p[2][1] - p[0][1]) - (p[2][0] - p[0][0]) * (p[1][1] - p[0][1])
            q = [(x, y, z0) for x, y in (p if area < 0 else [p[0], p[2], p[1]])]
            self.add_poly(q, cap_m)

    def to_object(self, collection=None, smooth=False, extras=None):
        mesh = bpy.data.meshes.new(self.name)
        mesh.from_pydata(self.verts, [], self.faces)
        mesh.update()
        for m in self.mats:
            mesh.materials.append(MATS[m])
        for poly, mi in zip(mesh.polygons, self.fmat):
            poly.material_index = mi
            poly.use_smooth = smooth
        mesh.validate(verbose=False)
        obj = bpy.data.objects.new(self.name, mesh)
        (collection or bpy.context.scene.collection).objects.link(obj)
        if extras:
            for k, v in extras.items():
                try:
                    obj[k] = v
                except Exception:
                    obj[k] = str(v)
        return obj


# ------------------------------------------------------------------ geometry helpers
def ensure_ccw(ring):
    a = sum(ring[i][0] * ring[(i + 1) % len(ring)][1] - ring[(i + 1) % len(ring)][0] * ring[i][1] for i in range(len(ring))) / 2
    return list(ring) if a > 0 else list(reversed(ring))


def edge_frames(ring):
    ring = ensure_ccw(ring)
    out = []
    n = len(ring)
    for i in range(n):
        ax, ay = ring[i]; bx, by = ring[(i + 1) % n]
        dx, dy = bx - ax, by - ay
        L = math.hypot(dx, dy)
        if L < 1e-6:
            continue
        ux, uy = dx / L, dy / L
        out.append({"index": i, "a": (ax, ay), "b": (bx, by), "length": L, "u": (ux, uy), "n": (uy, -ux),
                    "azimuth_deg": (math.degrees(math.atan2(ux, uy)) % 360.0)})
    return out


def seed_of(s):
    h = 0
    for ch in s:
        h = (h * 131 + ord(ch)) & 0xFFFFFFFF
    return h


def floor_height(b):
    return 3.0 if (b.get("is_residential") or b.get("is_annex")) else 3.3


def window_layout(b):
    edges = edge_frames(b["ring"])
    rng = seed_of(b["id"] + "facade")
    fh = floor_height(b)
    nfloors = max(1, int(round(b["height_m"] / fh)))
    windows = []; doors = []
    for e in edges:
        L = e["length"]
        if L < 2.2:
            continue
        bay = 2.7; margin = 1.15
        n = int((L - 2 * margin + (bay - 1.15)) // bay)
        if n < 1:
            continue
        used = (n - 1) * bay + 1.15
        start = (L - used) / 2.0 + (rng % 7 - 3) * 0.03
        for k in range(n):
            u0 = start + k * bay; u1 = u0 + 1.15
            for f in range(nfloors):
                z0 = f * fh + 0.95; z1 = z0 + 1.35
                if z1 + 0.3 > b["height_m"]:
                    continue
                windows.append({"edge": e["index"], "u0": round(u0, 3), "u1": round(u1, 3), "z0": round(z0, 3), "z1": round(z1, 3), "floor": f})
        if b.get("is_residential") and L > 6.0 and e["index"] == edges[0]["index"]:
            du = L / 2.0 + ((rng >> 8) % 5 - 2) * 0.35
            du = max(1.4, min(L - 1.4, du))
            doors.append({"edge": e["index"], "u0": round(du - 0.5, 3), "u1": round(du + 0.5, 3), "z0": 0.0, "z1": 2.1})
            windows = [w for w in windows if not (w["edge"] == e["index"] and w["floor"] == 0 and not (w["u1"] < du - 0.8 or w["u0"] > du + 0.8))]
    return {"floor_height": fh, "floors": nfloors, "windows": windows, "doors": doors, "edges": edges}


def balconies(b, wl):
    if not b.get("is_residential"):
        return []
    rng = seed_of(b["id"] + "balcony")
    edges = {e["index"]: e for e in wl["edges"]}
    out = []
    for w in wl["windows"]:
        e = edges[w["edge"]]
        if e["length"] < 5.0:
            continue
        bay = int(round((w["u0"] - 1.15) / 2.7))
        if (bay + (rng % 3)) % 3 != 0:
            continue
        if w["floor"] == 0 or w["floor"] % 2 == 0:
            continue
        out.append({"edge": e["index"], "u0": round(w["u0"] - 0.65, 3), "u1": round(w["u1"] + 0.65, 3), "z": round(w["z0"] - 0.12, 3), "depth": 1.05, "floor": w["floor"]})
    return out


def ac_units(b, wl):
    """Deterministic split-AC boxes below some upper-floor windows (set slightly aside)."""
    if not b.get("is_residential") or b["height_m"] < 15:
        return []
    rng = seed_of(b["id"] + "ac")
    edges = {e["index"]: e for e in wl["edges"]}
    out = []
    for w in wl["windows"]:
        if w["floor"] < 2:
            continue
        if (w["edge"] * 7 + int(w["u0"] * 10) + w["floor"] * 3 + rng) % 5 != 0:
            continue
        e = edges[w["edge"]]
        out.append({"edge": e["index"], "u": round(w["u1"] + 0.38, 3), "z": round(w["z0"] + 0.25, 3)})
    return out


# ------------------------------------------------------------------ terrain sampler
class Terrain:
    def __init__(self, grid, oz):
        self.g = grid["grid"]; self.z = grid["z"]; self.oz = oz

    def zrel(self, x, y):
        g = self.g
        fx = min(max((x - g["x_min"]) / (g["x_max"] - g["x_min"]) * (g["nx"] - 1), 0), g["nx"] - 1.000001)
        fy = min(max((y - g["y_min"]) / (g["y_max"] - g["y_min"]) * (g["ny"] - 1), 0), g["ny"] - 1.000001)
        ix, iy = int(fx), int(fy); tx, ty = fx - ix, fy - iy
        z = self.z
        return (1 - tx) * (1 - ty) * z[iy][ix] + tx * (1 - ty) * z[iy][ix + 1] + (1 - tx) * ty * z[iy + 1][ix] + tx * ty * z[iy + 1][ix + 1] - self.oz


def build_terrain(terr, B):
    g = terr.g
    n = g["nx"]
    xs = [g["x_min"] + (g["x_max"] - g["x_min"]) * i / (n - 1) for i in range(n)]
    ys = [g["y_min"] + (g["y_max"] - g["y_min"]) * j / (n - 1) for j in range(n)]
    base = len(B.verts)
    for j in range(n):
        for i in range(n):
            B.verts.append((xs[i], ys[j], terr.z[j][i] - terr.oz))
    for j in range(n - 1):
        for i in range(n - 1):
            a = base + j * n + i; b = a + 1; c = a + n + 1; d = a + n
            B.faces.append((a, b, c, d)); B.fmat.append(0)


def add_ribbon(B, pts, width, zfun, m, zoff=0.0, lift_per_point=None):
    """Flat ribbon polygon along polyline pts [(x,y)...] with normals in plane."""
    n = len(pts)
    if n < 2:
        return
    left = []; right = []
    for i in range(n):
        if i == 0:
            dx, dy = pts[1][0] - pts[0][0], pts[1][1] - pts[0][1]
        elif i == n - 1:
            dx, dy = pts[-1][0] - pts[-2][0], pts[-1][1] - pts[-2][1]
        else:
            dx, dy = pts[i + 1][0] - pts[i - 1][0], pts[i + 1][1] - pts[i - 1][1]
        L = math.hypot(dx, dy) or 1.0
        nx, ny = -dy / L, dx / L
        hw = width / 2
        left.append((pts[i][0] + nx * hw, pts[i][1] + ny * hw))
        right.append((pts[i][0] - nx * hw, pts[i][1] - ny * hw))
    for i in range(n - 1):
        z0 = zfun(*pts[i]) + zoff; z1 = zfun(*pts[i + 1]) + zoff
        a = (left[i][0], left[i][1], z0); b = (right[i][0], right[i][1], z0)
        c = (right[i + 1][0], right[i + 1][1], z1); d = (left[i + 1][0], left[i + 1][1], z1)
        # ensure upward normal: CCW for +Z
        B.add_poly([a, b, c, d], m)


def road_width(r):
    if r.get("largeur_attr_m"):
        try:
            return max(2.0, float(r["largeur_attr_m"]))
        except Exception:
            pass
    nat = r.get("nature") or ""
    if "2 chaussées" in nat:
        return 13.0
    if "1 chaussée" in nat:
        return 7.0
    if nat in ("Sentier", "Escalier"):
        return 1.6
    if nat == "Chemin":
        return 2.6
    if nat == "Rond-point":
        return 9.0
    return 5.0


# ------------------------------------------------------------------ buildings
def build_building(b, terr, collection):
    ring = ensure_ccw(b["ring"])
    z0 = b["z_base_local"]; z1 = b["z_top_local"]
    h = max(0.5, z1 - z0)
    wl = window_layout(b)
    edges = {e["index"]: e for e in wl["edges"]}
    rng = seed_of(b["id"])
    if b["is_residential"]:
        wall_m = ["wall_residential", "wall_residential", "wall_residential_ochre", "wall_residential_rose"][rng % 4]
        roof_m = "roof_terracotta" if (rng >> 3) % 3 == 0 else "roof_zinc"
    elif b["usage"] == "Commercial et services":
        wall_m = "wall_commercial"; roof_m = "roof_flat"
    else:
        wall_m = "wall_other"; roof_m = "roof_zinc" if (rng >> 4) % 2 == 0 else "roof_flat"

    mats = [wall_m, roof_m, "trim_concrete", "window_glass", "window_frame", "door", "balcony_metal", "ac_unit"]
    B = MB(b["id"], mats)
    # main prism
    B.add_prism(ring, z0, z1, wall_m, roof_m)
    # base trim band slightly proud of facade
    for e in wl["edges"]:
        a = e["a"]; u = e["u"]; n = e["n"]; L = e["length"]
        off = 0.04
        p1 = (a[0] + off * n[0], a[1] + off * n[1], z0)
        p2 = (a[0] + L * u[0] + off * n[0], a[1] + L * u[1] + off * n[1], z0)
        p3 = (p2[0], p2[1], z0 + 0.45); p4 = (p1[0], p1[1], z0 + 0.45)
        B.add_poly([p1, p2, p3, p4], "trim_concrete")
    # parapet on roof edges
    par_h = 0.55 if h > 6 else 0.25
    par_w = 0.22
    for e in wl["edges"]:
        a = e["a"]; u = e["u"]; n = e["n"]; L = e["length"]
        ix, iy = -n[0], -n[1]
        p = [(a[0] + ix * par_w, a[1] + iy * par_w), (a[0] + L * u[0] + ix * par_w, a[1] + L * u[1] + iy * par_w),
             (a[0] + L * u[0], a[1] + L * u[1]), (a[0], a[1])]
        # outer wall, inner wall, top
        po = [(q[0], q[1], z1 + par_h) for q in p]
        pb = [(q[0], q[1], z1 - 0.02) for q in p]
        B.add_poly([pb[0], pb[1], po[1], po[0]], wall_m)       # outer face (CCW edge outward)
        B.add_poly([po[3], po[2], pb[2], pb[3]], wall_m)       # inner face
        B.add_poly([po[0], po[1], po[2], po[3]], "trim_concrete")  # top
    # roof details: stair bulkhead / chimneys / AC plant
    cx = sum(p[0] for p in ring) / len(ring); cy = sum(p[1] for p in ring) / len(ring)
    if h > 8 and b["area_m2"] > 120:
        # find safe interior point: ring centroid may be outside concave ring -> use bbox center weighted toward centroid
        px = 0.5 * cx + 0.5 * (min(p[0] for p in ring) + max(p[0] for p in ring)) / 2
        py = 0.5 * cy + 0.5 * (min(p[1] for p in ring) + max(p[1] for p in ring)) / 2
        B.add_box((px, py, z1 + 1.25), (1.3, 1.1, 1.25), wall_m, rot=(rng % 7) * 0.3, mats={"top": roof_m})
        if (rng >> 2) % 2 == 0:
            B.add_box((px + 2.2, py - 1.0, z1 + 0.45), (0.45, 0.35, 0.45), "trim_concrete")
    # windows, doors
    for w in wl["windows"]:
        e = edges[w["edge"]]
        a = e["a"]; u = e["u"]; n = e["n"]
        def fp(uu, off, zz):
            return (a[0] + uu * u[0] + off * n[0], a[1] + uu * u[1] + off * n[1], zz)
        # white surround (slightly larger, offset 0.03)
        m = 0.07
        B.add_poly([fp(w["u0"] - m, 0.03, w["z0"] - m), fp(w["u1"] + m, 0.03, w["z0"] - m),
                    fp(w["u1"] + m, 0.03, w["z1"] + m), fp(w["u0"] - m, 0.03, w["z1"] + m)], "window_frame")
        # glass (offset 0.055)
        B.add_poly([fp(w["u0"], 0.055, w["z0"]), fp(w["u1"], 0.055, w["z0"]),
                    fp(w["u1"], 0.055, w["z1"]), fp(w["u0"], 0.055, w["z1"])], "window_glass")
        # sill
        c = fp((w["u0"] + w["u1"]) / 2, 0.09, w["z0"] - 0.09)
        ang = math.atan2(u[1], u[0])
        B.add_box(c, ((w["u1"] - w["u0"]) / 2 + 0.12, 0.07, 0.045), "window_frame", rot=ang)
        # window mullion
        cm = fp((w["u0"] + w["u1"]) / 2, 0.06, (w["z0"] + w["z1"]) / 2)
        B.add_box(cm, (0.025, 0.02, (w["z1"] - w["z0"]) / 2), "window_frame", rot=ang)
    for d in wl["doors"]:
        e = edges[d["edge"]]
        a = e["a"]; u = e["u"]; n = e["n"]
        def fd(uu, off, zz):
            return (a[0] + uu * u[0] + off * n[0], a[1] + uu * u[1] + off * n[1], zz)
        B.add_poly([fd(d["u0"] - 0.06, 0.035, z0 + 0.45), fd(d["u1"] + 0.06, 0.035, z0 + 0.45),
                    fd(d["u1"] + 0.06, 0.035, z0 + d["z1"] + 0.06), fd(d["u0"] - 0.06, 0.035, z0 + d["z1"] + 0.06)], "window_frame")
        B.add_poly([fd(d["u0"], 0.06, z0 + 0.45), fd(d["u1"], 0.06, z0 + 0.45),
                    fd(d["u1"], 0.06, z0 + d["z1"]), fd(d["u0"], 0.06, z0 + d["z1"])], "door")
        # canopy above door
        c = fd((d["u0"] + d["u1"]) / 2, 0.38, z0 + d["z1"] + 0.22)
        ang = math.atan2(u[1], u[0])
        B.add_box(c, ((d["u1"] - d["u0"]) / 2 + 0.25, 0.38, 0.05), "trim_concrete", rot=ang)
    # balconies
    for bal in balconies(b, wl):
        e = edges[bal["edge"]]
        a = e["a"]; u = e["u"]; n = e["n"]
        uc = (bal["u0"] + bal["u1"]) / 2; halfw = (bal["u1"] - bal["u0"]) / 2
        zc = z0 + bal["z"]
        ang = math.atan2(u[1], u[0])
        cc = (a[0] + uc * u[0] + (bal["depth"] / 2) * n[0], a[1] + uc * u[1] + (bal["depth"] / 2) * n[1], zc)
        B.add_box(cc, (halfw, bal["depth"] / 2, 0.06), "trim_concrete", rot=ang)
        # railing: front panel + two sides
        fr = (a[0] + uc * u[0] + (bal["depth"] - 0.03) * n[0], a[1] + uc * u[1] + (bal["depth"] - 0.03) * n[1], zc + 0.52)
        B.add_box(fr, (halfw, 0.03, 0.5), "balcony_metal", rot=ang)
        for sgn in (-1, 1):
            us = uc + sgn * (halfw - 0.02)
            sc = (a[0] + us * u[0] + (bal["depth"] / 2) * n[0], a[1] + us * u[1] + (bal["depth"] / 2) * n[1], zc + 0.52)
            B.add_box(sc, (0.03, bal["depth"] / 2, 0.5), "balcony_metal", rot=ang)
    # AC units
    for ac in ac_units(b, wl):
        e = edges[ac["edge"]]
        a = e["a"]; u = e["u"]; n = e["n"]
        c = (a[0] + ac["u"] * u[0] + 0.22 * n[0], a[1] + ac["u"] * u[1] + 0.22 * n[1], z0 + ac["z"])
        ang = math.atan2(u[1], u[0])
        B.add_box(c, (0.42, 0.18, 0.28), "ac_unit", rot=ang)
        # bracket under unit
        cb = (c[0], c[1], c[2] - 0.31)
        B.add_box(cb, (0.30, 0.16, 0.03), "balcony_metal", rot=ang)

    extras = {"building_id": b["id"], "usage": b["usage"], "is_residential": bool(b["is_residential"]),
              "height_m": float(b["height_m"]), "z_base": float(z0), "z_top": float(z1),
              "date_apparition": b["date_apparition"] or "unknown", "etages": b["etages_attr"] if b["etages_attr"] is not None else -1,
              "logements": b["logements_attr"] if b["logements_attr"] is not None else -1, "source": "BD TOPO V3 batiment (IGN)"}
    obj = B.to_object(collection, extras=extras)
    return obj, len(wl["windows"])


# ------------------------------------------------------------------ pipes
def build_pipes(net, terr, coll_pipes, coll_comp):
    P = MB("Gas_Synthetic_Pipes", ["pipe_gas_yellow"])
    C = MB("Gas_Synthetic_Components", ["pipe_gas_yellow", "valve_red", "metal_grey", "meter_box"])
    for el in net["elements"]:
        g = el["geometry"]; t = el["type"]
        r = el.get("radius_m", 0.03) or 0.03
        if g["kind"] == "polyline":
            cs = g["coords"]
            for p, q in zip(cs[:-1], cs[1:]):
                P.add_cyl(p, q, r, "pipe_gas_yellow", seg=8)
            if t == "elbow":
                P.add_sphere(cs[0], r * 1.35, "pipe_gas_yellow", seg=8, rings=4)
        else:
            c = g["coords"][0]
            sz = el.get("size_m", [0.12, 0.12, 0.12])
            if t == "tee":
                C.add_box(c, (sz[0] / 2, sz[1] / 2, sz[2] / 2), "pipe_gas_yellow")
                # small vertical stub showing branch
                C.add_cyl(c, (c[0], c[1], c[2] + 0.35), r * 1.4, "pipe_gas_yellow", seg=8)
            elif t == "elbow":
                P.add_sphere(c, r * 1.5, "pipe_gas_yellow", seg=8, rings=4)
            elif t == "valve":
                C.add_box(c, (sz[0] / 2, sz[1] / 2, sz[2] / 2), "valve_red")
                C.add_cyl((c[0], c[1] + 0.0, c[2] + sz[2] / 2), (c[0], c[1], c[2] + sz[2] / 2 + 0.16), 0.025, "metal_grey", seg=6)
                C.add_cyl((c[0] - 0.09, c[1], c[2] + sz[2] / 2 + 0.16), (c[0] + 0.09, c[1], c[2] + sz[2] / 2 + 0.16), 0.075, "valve_red", seg=10)
            elif t == "meter":
                ang = math.radians(el.get("orientation_deg", 0.0))
                C.add_box(c, (0.14, 0.10, 0.18), "meter_box", rot=ang)
            elif t == "sleeve":
                ang = math.radians(el.get("orientation_deg", 0.0))
                C.add_box(c, (0.06, 0.12, 0.06), "metal_grey", rot=ang)
            elif t == "bracket":
                ang = math.radians(el.get("orientation_deg", 0.0))
                C.add_box(c, (sz[0] / 2, sz[1] / 2, sz[2] / 2), "metal_grey", rot=ang)
            elif t == "endcap":
                C.add_sphere(c, r * 1.6, "pipe_gas_yellow", seg=8, rings=4)
    po = P.to_object(coll_pipes, smooth=True, extras={"layer": "synthetic_gas", "source": "synthetic", "render_role": "pipes"})
    co = C.to_object(coll_comp, extras={"layer": "synthetic_gas", "source": "synthetic", "render_role": "components"})
    return po, co


def build_grdf_reference(city, terr, coll):
    B = MB("GRDF_Reference", ["grdf_orange"])
    segs = city["grdf_reference"]
    import numpy as np
    for s in segs:
        for (x1, y1), (x2, y2) in zip(s["coords"][:-1], s["coords"][1:]):
            L = math.hypot(x2 - x1, y2 - y1)
            if L < 0.05:
                continue
            n = max(1, int(L / 1.5))
            for k in range(n):
                t0 = k / n; t1 = (k + 1) / n
                ax = x1 + (x2 - x1) * t0; ay = y1 + (y2 - y1) * t0
                bx = x1 + (x2 - x1) * t1; by = y1 + (y2 - y1) * t1
                z0 = terr.zrel(ax, ay) + 0.09; z1 = terr.zrel(bx, by) + 0.09
                dx, dy = bx - ax, by - ay; LL = math.hypot(dx, dy) or 1
                nx, ny = -dy / LL * 0.16, dx / LL * 0.16
                B.add_poly([(ax - nx, ay - ny, z0), (bx - nx, by - ny, z1), (bx + nx, by + ny, z1), (ax + nx, ay + ny, z0)], "grdf_orange")
    return B.to_object(coll, extras={"layer": "grdf_reference", "source": "GRDF public reference (line geometry only; depth unknown)"})


def build_roads(city, terr, coll):
    B = MB("Roads", ["road_asphalt", "road_sidewalk", "road_path"])
    for r in city["roads"]:
        pts = r["coords"]
        nat = r.get("nature") or ""
        w = road_width(r)
        if r.get("is_bridge"):
            # flat deck between gravity ends at a level slightly above banks
            zs = [terr.zrel(x, y) for x, y in pts]
            z_end0 = zs[0]; z_end1 = zs[-1]
            deck = max(zs) + 0.15
            zfun = lambda x, y, deck=deck: deck
        elif nat in ("Sentier", "Escalier"):
            zfun = lambda x, y: terr.zrel(x, y)
            add_ribbon(B, pts, w + 0.6, zfun, "road_sidewalk", zoff=0.035)
            add_ribbon(B, pts, w, zfun, "road_path", zoff=0.07)
            continue
        else:
            zfun = lambda x, y: terr.zrel(x, y)
        if nat.startswith("Route") or nat in ("Rond-point", "Bretelle"):
            if nat == "Route à 2 chaussées":
                add_ribbon(B, pts, w + 3.2, zfun, "road_sidewalk", zoff=0.04)
                add_ribbon(B, pts, w, zfun, "road_asphalt", zoff=0.075)
            else:
                add_ribbon(B, pts, w + 2.6, zfun, "road_sidewalk", zoff=0.04)
                add_ribbon(B, pts, w, zfun, "road_asphalt", zoff=0.075)
        else:
            add_ribbon(B, pts, w + 0.5, zfun, "road_sidewalk", zoff=0.035)
            add_ribbon(B, pts, w, zfun, "road_path", zoff=0.07)
    return B.to_object(coll, extras={"layer": "roads", "source": "BD TOPO V3 troncon_de_route (IGN); widths from attribute or nature default"})


def _pip(ring, x, y):
    inside = False
    n = len(ring)
    for i in range(n):
        x1, y1 = ring[i]; x2, y2 = ring[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            if x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
                inside = not inside
    return inside


def _dseg(px, py, ax, ay, bx, by):
    vx, vy = bx - ax, by - ay
    L2 = vx * vx + vy * vy
    t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((px - ax) * vx + (py - ay) * vy) / L2))
    return math.hypot(px - (ax + t * vx), py - (ay + t * vy))


def _dist_ring(ring, x, y):
    n = len(ring)
    return min(_dseg(x, y, ring[i][0], ring[i][1], ring[(i + 1) % n][0], ring[(i + 1) % n][1]) for i in range(n))


def _area(ring):
    return abs(sum(ring[i][0] * ring[(i + 1) % len(ring)][1] - ring[(i + 1) % len(ring)][0] * ring[i][1] for i in range(len(ring)))) / 2


def build_vegetation(city, terr, coll, buildings):
    V = MB("Vegetation_Ground", ["veg_lawn"])
    T = MB("Trees", ["tree_trunk", "tree_crown"])
    brings = [b["ring"] for b in buildings]
    rng = random.Random(20261222)
    ntrees = 0
    for v in city["vegetation"]:
        ring = ensure_ccw(v["ring"])
        if len(ring) < 3 or _area(ring) < 4:
            continue
        try:
            tris = geometry.tessellate_polygon([[Vector((x, y, 0)) for x, y in ring]])
        except Exception:
            continue
        for t in tris:
            p = [ring[i] for i in t]
            a = (p[1][0] - p[0][0]) * (p[2][1] - p[0][1]) - (p[2][0] - p[0][0]) * (p[1][1] - p[0][1])
            q = p if a > 0 else [p[0], p[2], p[1]]
            V.add_poly([(x, y, terr.zrel(x, y) + 0.05) for x, y in q], "veg_lawn")
        area = _area(ring)
        if area < 20:
            continue
        xs_ = [p[0] for p in ring]; ys_ = [p[1] for p in ring]
        minx, maxx, miny, maxy = min(xs_), max(xs_), min(ys_), max(ys_)
        step = 5.5
        ys = miny
        while ys <= maxy:
            xs = minx
            while xs <= maxx:
                px = xs + rng.uniform(-1.2, 1.2); py = ys + rng.uniform(-1.2, 1.2)
                if _pip(ring, px, py) and _dist_ring(ring, px, py) > 1.2 and all(_dist_ring(br, px, py) > 1.8 for br in brings):
                    if rng.random() < 0.55:
                        z = terr.zrel(px, py)
                        th = rng.uniform(3.2, 5.5)
                        cr = rng.uniform(1.5, 2.4)
                        T.add_cyl((px, py, z), (px, py, z + th * 0.55), 0.16, "tree_trunk", seg=6, caps=False)
                        T.add_sphere((px, py, z + th * 0.72), cr, "tree_crown", seg=8, rings=5, scale=(1, 1, 0.9))
                        ntrees += 1
                xs += step
            ys += step
    vo = V.to_object(coll, extras={"layer": "vegetation", "source": "BD TOPO V3 zone_de_vegetation (IGN)"})
    to = T.to_object(coll, smooth=True, extras={"layer": "trees", "count": ntrees, "note": "procedural trees inside BD TOPO vegetation polygons"})
    return vo, to, ntrees


# ------------------------------------------------------------------ render rig
def setup_rig(previews_dir, net=None, city=None, terr=None):
    sc = bpy.context.scene
    coll = bpy.data.collections.new("PreviewRig")
    sc.collection.children.link(coll)
    # world light
    world = bpy.data.worlds.new("World")
    sc.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes["Background"]
    bg.inputs[0].default_value = (0.55, 0.70, 0.88, 1.0)
    bg.inputs[1].default_value = 0.75
    # sun
    sun_data = bpy.data.lights.new("Sun", type="SUN")
    sun_data.energy = 4.2
    sun_data.angle = math.radians(2.0)
    sun = bpy.data.objects.new("Sun", sun_data)
    sun.rotation_euler = (math.radians(52), math.radians(8), math.radians(-38))
    coll.objects.link(sun)
    cams = []
    views = [
        ("01_aerial_southwest", (-175, -170, 135), (5, 5, 8), 32),
        ("02_street_northblock", (8, 18, terr.zrel(8, 18) + 2.0 if terr else 2.2), (82, 116, 14), 30),
        ("04_top_down", (0, 0, 330), (0, 0, 0), 30),
    ]
    # 03: gas facade closeup computed from the synthetic network (riser / meter / wrap)
    if net and terr:
        served = [s for s in net["served"] if s.get("corner_wrap")] or net["served"]
        s0 = max(served, key=lambda s: s["wrap_total_m"])
        bid = s0["building_id"]
        meter = next(e for e in net["elements"] if e["building_id"] == bid and e["type"] == "meter")
        riser = next(e for e in net["elements"] if e["building_id"] == bid and e["type"] == "riser")
        c = meter["geometry"]["coords"][0]
        ang = math.radians(meter.get("orientation_deg", 0.0))
        nx, ny = math.cos(ang), math.sin(ang)
        cam_pos = (c[0] + nx * 5.0 + ny * 1.6, c[1] + ny * 5.0 - nx * 1.6, c[2] + 0.9)
        cam_tgt = (riser["geometry"]["coords"][0][0], riser["geometry"]["coords"][0][1], c[2] - 0.1)
        views.insert(2, ("03_facade_gas", cam_pos, cam_tgt, 28))
    for name, loc, tgt, lens in views:
        cd = bpy.data.cameras.new(name)
        cd.lens = lens
        cd.clip_start = 0.2; cd.clip_end = 1500
        cam = bpy.data.objects.new(name, cd)
        cam.location = loc
        d = Vector(tgt) - Vector(loc)
        cam.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
        coll.objects.link(cam)
        cams.append((name, cam))
    # render settings
    sc.render.engine = "CYCLES"
    sc.cycles.device = "CPU"
    sc.cycles.samples = 24
    sc.cycles.use_denoising = True
    sc.render.resolution_x = 1280
    sc.render.resolution_y = 800
    sc.render.resolution_percentage = 100
    sc.render.image_settings.file_format = "PNG"
    sc.view_settings.view_transform = "Standard"
    sc.view_settings.look = "Medium High Contrast"
    return cams


def main():
    args = parse_args()
    t0 = time.time()
    bpy.ops.wm.read_factory_settings(use_empty=True)
    define_materials()
    city = json.load(open(args.city, encoding="utf-8"))
    net = json.load(open(args.net, encoding="utf-8"))
    cfg_oz = city["meta"]["origin"]["altitude_m"]
    terr = Terrain(city["terrain"], cfg_oz)
    sc = bpy.context.scene
    sc.unit_settings.system = "METRIC"
    sc.unit_settings.scale_length = 1.0

    # collections for clean separation
    def new_coll(name):
        c = bpy.data.collections.new(name)
        sc.collection.children.link(c)
        return c
    c_build = new_coll("Buildings"); c_ground = new_coll("Ground"); c_roads = new_coll("Roads"); c_veg = new_coll("Vegetation")
    c_gas = new_coll("GasSynthetic"); c_grdf = new_coll("GRDFReference")

    # terrain + water
    TB = MB("Terrain", ["ground_grass"])
    build_terrain(terr, TB)
    terrain_obj = TB.to_object(c_ground, smooth=True, extras={"layer": "terrain", "source": "IGN RGE ALTI 31x31 grid (bilinear interp.); z relative to origin alt 170.34 m NGF-IGN69"})
    WB = MB("River_Saone_WaterPlane", ["ground_water"])
    WB.add_poly([(-160, -160, -4.95), (160, -160, -4.95), (160, 160, -4.95), (-160, 160, -4.95)], "ground_water")
    WB.to_object(c_ground, extras={"layer": "water", "note": "illustrative water plane at z=-4.95 m local; RGE ALTI ground below it is the river bed"})

    # buildings
    win_count = 0
    b_objs = []
    for b in city["buildings"]:
        obj, nw = build_building(b, terr, c_build)
        win_count += nw
        b_objs.append(obj)
    print(f"buildings: {len(b_objs)} | windows: {win_count}")

    roads = build_roads(city, terr, c_roads)
    veg, trees, ntree = build_vegetation(city, terr, c_veg, city["buildings"])
    print("trees:", ntree)
    grdf = build_grdf_reference(city, terr, c_grdf)
    gp, gc = build_pipes(net, terr, c_gas, c_gas)

    # preview rig
    cams = setup_rig(args.previews, net, city, terr)
    os.makedirs(args.previews, exist_ok=True)
    os.makedirs(os.path.dirname(args.blend), exist_ok=True)

    # save blend
    bpy.ops.wm.save_as_mainfile(filepath=args.blend)
    print("saved blend:", args.blend)

    # export GLB (no preview cameras/lights)
    bpy.ops.object.select_all(action="DESELECT")
    bpy.ops.export_scene.gltf(filepath=args.glb, export_format="GLB", export_apply=True, export_yup=True,
                              export_cameras=False, export_lights=False, export_extras=True, use_selection=False,
                              export_materials="EXPORT")
    print("exported glb:", args.glb, os.path.getsize(args.glb), "bytes")

    # renders
    if not args.no_render:
        sc = bpy.context.scene
        # hide preview objects from statistics
        for name, cam in cams:
            sc.camera = cam
            sc.render.filepath = os.path.join(args.previews, name + ".png")
            t1 = time.time()
            bpy.ops.render.render(write_still=True)
            print(f"rendered {name} in {time.time()-t1:.1f}s")
    print(f"TOTAL {time.time()-t0:.1f}s")


if __name__ == "__main__":
    main()
