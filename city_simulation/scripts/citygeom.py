"""Shared deterministic geometry helpers for the Lyon Vaise city model.

Used by both the synthetic gas-network generator (step 04) and the Blender
building generator (step 05) so that facade windows, doors, balconies and gas
risers/wrap pipes are laid out consistently from the same seed.
"""
from __future__ import annotations

import hashlib
import math

import numpy as np


def signed_area(ring):
    a = 0.0
    n = len(ring)
    for i in range(n):
        x1, y1 = ring[i]
        x2, y2 = ring[(i + 1) % n]
        a += x1 * y2 - x2 * y1
    return a / 2.0


def ensure_ccw(ring):
    return list(ring) if signed_area(ring) > 0 else list(reversed(ring))


def edge_frames(ring):
    """Return list of dicts for each CCW edge: a, b, length, unit tangent, outward normal, azimuth."""
    ring = ensure_ccw(ring)
    out = []
    n = len(ring)
    for i in range(n):
        ax, ay = ring[i]
        bx, by = ring[(i + 1) % n]
        dx, dy = bx - ax, by - ay
        L = math.hypot(dx, dy)
        if L < 1e-6:
            continue
        ux, uy = dx / L, dy / L
        # for CCW ring interior is to the left, so outward normal is to the right
        nx, ny = uy, -ux
        out.append({"index": i, "a": (ax, ay), "b": (bx, by), "length": L, "u": (ux, uy), "n": (nx, ny),
                    "azimuth_deg": (math.degrees(math.atan2(ux, uy)) % 360.0)})
    return out


def point_in_poly(ring, x, y):
    inside = False
    n = len(ring)
    for i in range(n):
        x1, y1 = ring[i]
        x2, y2 = ring[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            xin = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < xin:
                inside = not inside
    return inside


def dist_point_segment(px, py, ax, ay, bx, by):
    vx, vy = bx - ax, by - ay
    L2 = vx * vx + vy * vy
    if L2 < 1e-12:
        return math.hypot(px - ax, py - ay), 0.0
    t = max(0.0, min(1.0, ((px - ax) * vx + (py - ay) * vy) / L2))
    qx, qy = ax + t * vx, ay + t * vy
    return math.hypot(px - qx, py - qy), t


def point_in_ring_dist(ring, x, y):
    """Signed distance to ring: negative inside, positive outside."""
    d = min(dist_point_segment(x, y, a[0], a[1], b[0], b[1])[0] for a, b in zip(ring, ring[1:] + ring[:1]))
    return -d if point_in_poly(ring, x, y) else d


def seed_of(bid, salt=""):
    h = hashlib.sha256(f"{bid}:{salt}".encode()).hexdigest()
    return int(h[:8], 16)


def floor_height(b):
    """Storey height used for facade openings: 3.0 m residential, 3.3 m other."""
    if b.get("is_annex"):
        return 3.0
    return 3.0 if b.get("is_residential") else 3.3


def window_layout(b):
    """Deterministic window/door rectangles on every facade edge.

    Each window: edge index, u0, u1 (metres along edge from edge.a), z0, z1 (metres above building base = z_base).
    Pattern per edge: piers at both ends >= 1.0 m, window width 1.15 m, pier spacing 1.55 m (bay 2.7 m).
    Ground-floor door on the street-facing edge replaces one window bay (door 0.95 m wide, z 0..2.05 m).
    """
    rng = seed_of(b["id"], "facade")
    fh = floor_height(b)
    nfloors = max(1, int(round(b["height_m"] / fh)))
    edges = edge_frames(b["ring"])
    windows = []
    doors = []
    for e in edges:
        L = e["length"]
        if L < 2.2:
            continue
        bay = 2.7
        margin = 1.15
        n = int((L - 2 * margin + (bay - 1.15)) // bay)
        if n < 1:
            continue
        used = (n - 1) * bay + 1.15
        start = (L - used) / 2.0 + (rng % 7 - 3) * 0.03
        for k in range(n):
            u0 = start + k * bay
            u1 = u0 + 1.15
            for f in range(nfloors):
                z0 = f * fh + 0.95
                z1 = z0 + 1.35
                if z1 + 0.3 > b["height_m"]:
                    continue
                windows.append({"edge": e["index"], "u0": round(u0, 3), "u1": round(u1, 3), "z0": round(z0, 3), "z1": round(z1, 3), "floor": f})
        # ground-floor door near middle of edge on first edge of residential buildings
        if b.get("is_residential") and L > 6.0 and e["index"] == edges[0]["index"]:
            du = L / 2.0 + ((rng >> 8) % 5 - 2) * 0.35
            du = max(1.4, min(L - 1.4, du))
            doors.append({"edge": e["index"], "u0": round(du - 0.5, 3), "u1": round(du + 0.5, 3), "z0": 0.0, "z1": 2.1})
            # remove ground-floor window at door position
            windows = [w for w in windows if not (w["edge"] == e["index"] and w["floor"] == 0 and not (w["u1"] < du - 0.8 or w["u0"] > du + 0.8))]
    return {"floor_height": fh, "floors": nfloors, "windows": windows, "doors": doors, "edges": edges}


def balconies(b):
    """Deterministic balconies: residential buildings with >= 5 floors, on some windows of the south/west-facing edges."""
    if not b.get("is_residential"):
        return []
    wl = window_layout(b)
    edges = {e["index"]: e for e in wl["edges"]}
    rng = seed_of(b["id"], "balcony")
    out = []
    for w in wl["windows"]:
        e = edges[w["edge"]]
        if e["length"] < 5.0:
            continue
        # balconies on alternating bays, floors 1..n-1, facing azimuth within 60..250 deg (south/west side)
        bay = int(round((w["u0"] - 1.15) / 2.7))
        if (bay + (rng % 3)) % 3 != 0:
            continue
        if w["floor"] == 0 or w["floor"] % 2 == 0:
            continue
        az = e["azimuth_deg"]
        out.append({"edge": e["index"], "u0": round(w["u0"] - 0.65, 3), "u1": round(w["u1"] + 0.65, 3),
                    "z": round(w["z0"] - 0.12, 3), "depth": 1.1, "floor": w["floor"], "azimuth": round(az, 1)})
    return out
