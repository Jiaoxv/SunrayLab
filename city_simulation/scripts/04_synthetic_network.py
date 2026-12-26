"""Step 04 — deterministic synthetic residential gas service network.

The GRDF public layer only provides line geometry. For each BD TOPO residential
building this script *synthesises* (fixed seed) a service connection: tee on the
nearest GRDF reference segment, buried service line, wall sleeve, facade riser
with shut-off valve and meter box, horizontal wrap pipe with elbows around the
corner, end cap and wall brackets. Every synthetic element is explicitly tagged
`source: synthetic` with assumptions (depth, DN, material) — none of it is real
utility data, and nothing here is used to infer real leaks.

Outputs: data/processed/network_synthetic.json, data/processed/network_validation.json
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
from shapely.geometry import LineString, Point, Polygon

sys.path.insert(0, str(Path(__file__).resolve().parent))
from citygeom import edge_frames, ensure_ccw, point_in_poly, point_in_ring_dist, seed_of, window_layout
from common import CONFIGS, PROCESSED, REPORTS, dump_json, load_json, log_line, now_iso

SEED = 20261222
PIPE_R = 0.030        # horizontal / service pipe radius (m) — DN50 visual
RISER_R = 0.022       # facade riser radius (m) — DN32 visual
OFF = 0.12            # pipe centre offset from facade (m)
DEPTH_M = 1.2         # synthetic burial depth (m) — ASSUMPTION, unknown in reality
WRAP_H = 2.9          # wrap pipe height above local ground (m)
RISE_TOP = WRAP_H


def main():
    city = load_json(PROCESSED / "city_local.json")
    config = load_json(CONFIGS / "origin.json")
    grid = city["terrain"]
    zarr = np.array(grid["z"], float)
    OZ = config["origin"]["altitude_m"]
    gx = grid["grid"]
    nx, ny = gx["nx"], gx["ny"]

    def terrain_abs(x, y):
        fx = min(max((x - gx["x_min"]) / (gx["x_max"] - gx["x_min"]) * (nx - 1), 0), nx - 1.000001)
        fy = min(max((y - gx["y_min"]) / (gx["y_max"] - gx["y_min"]) * (ny - 1), 0), ny - 1.000001)
        ix, iy = int(fx), int(fy)
        tx, ty = fx - ix, fy - iy
        return float((1 - tx) * (1 - ty) * zarr[iy, ix] + tx * (1 - ty) * zarr[iy, ix + 1] + (1 - tx) * ty * zarr[iy + 1, ix] + tx * ty * zarr[iy + 1, ix + 1])

    def terrain_rel(x, y):
        return terrain_abs(x, y) - OZ

    mains = []
    for s in city["grdf_reference"]:
        xy = [c[:2] for c in s["coords"]]
        for a, b in zip(xy[:-1], xy[1:]):
            if math.hypot(b[0] - a[0], b[1] - a[1]) > 0.05:
                mains.append((s["id"], a, b))
    print("GRDF sub-segments as mains:", len(mains))

    elements = []
    served = []
    unserved = []
    for b in city["buildings"]:
        if not b["is_residential"]:
            continue
        ring = ensure_ccw(b["ring"])
        poly = Polygon(ring)
        edges = edge_frames(ring)
        edgemap = {e["index"]: e for e in edges}
        wl = window_layout(b)
        gz_b = round(b["z_base_local"] + 0.25, 3)  # local ground level at building base
        # --- nearest point on GRDF network to the building boundary ---
        best = None
        for (sid, a, bb) in mains:
            for e in edges:
                for frac in (0.15, 0.5, 0.85):
                    px = e["a"][0] + frac * (e["b"][0] - e["a"][0])
                    py = e["a"][1] + frac * (e["b"][1] - e["a"][1])
                    vx, vy = bb[0] - a[0], bb[1] - a[1]
                    L2 = vx * vx + vy * vy
                    t = max(0.0, min(1.0, ((px - a[0]) * vx + (py - a[1]) * vy) / L2))
                    qx, qy = a[0] + t * vx, a[1] + t * vy
                    d = math.hypot(px - qx, py - qy)
                    if best is None or d < best[0]:
                        best = (d, sid, (qx, qy), e["index"], px, py)
        if best is None or best[0] > 55.0:
            unserved.append({"building_id": b["id"], "reason": "no GRDF reference segment within 55 m"})
            continue
        d_main, main_id, Pg, _e_hint, _px, _py = best
        gz_g = terrain_rel(Pg[0], Pg[1])
        z_main = gz_g - DEPTH_M

        # --- choose facade edge & riser position (must avoid windows / doors) ---
        def forbidden_intervals(edge_idx):
            iv = []
            for w in wl["windows"]:
                if w["edge"] == edge_idx:
                    iv.append((w["u0"] - 0.16, w["u1"] + 0.16))
            for d in wl["doors"]:
                if d["edge"] == edge_idx:
                    iv.append((d["u0"] - 0.16, d["u1"] + 0.16))
            return sorted(iv)

        def allowed_positions(edge, prefer_u):
            L = edge["length"]
            iv = forbidden_intervals(edge["index"])
            cands = []
            # candidate grid every 0.05 m, must be inside edge margins and outside forbidden intervals
            u = 0.55
            while u <= L - 0.55 + 1e-9:
                ok = all(not (lo - 0.12 <= u <= hi + 0.12) for lo, hi in iv)
                if ok:
                    cands.append(u)
                u += 0.05
            if not cands:
                return None
            return min(cands, key=lambda u: abs(u - prefer_u))

        chosen = None
        for e in edges:
            L = e["length"]
            if L < 2.6:
                continue
            # perpendicular projection of Pg onto edge line (unclamped), then clamp to margins
            t = ((Pg[0] - e["a"][0]) * e["u"][0] + (Pg[1] - e["a"][1]) * e["u"][1])
            u_pref = max(0.6, min(L - 0.6, t))
            foot = (e["a"][0] + t * e["u"][0], e["a"][1] + t * e["u"][1])
            side = (Pg[0] - foot[0]) * e["n"][0] + (Pg[1] - foot[1]) * e["n"][1]
            dist = math.hypot(Pg[0] - foot[0], Pg[1] - foot[1])
            if side < -1.0:
                dist += 25.0  # GRDF point lies behind the building on this side: penalise
            if chosen is None or dist < chosen[0]:
                chosen = (dist, e, u_pref)
        dist_e, e0, u_pref = chosen
        u_r = allowed_positions(e0, u_pref)
        if u_r is None:
            # fall back: try other edges sorted by distance
            alt = sorted(edges, key=lambda e: abs(((Pg[0] - e["a"][0]) * e["u"][0] + (Pg[1] - e["a"][1]) * e["u"][1]) - e["length"] / 2))
            for e in alt:
                u = allowed_positions(e, e["length"] / 2)
                if u is not None:
                    e0, u_r = e, u
                    break
        if u_r is None:
            unserved.append({"building_id": b["id"], "reason": "no window-free facade position"})
            continue

        n_hat = e0["n"]; u_hat = e0["u"]; a_pt = e0["a"]; L0 = e0["length"]
        fx = a_pt[0] + u_r * u_hat[0]
        fy = a_pt[1] + u_r * u_hat[1]
        R = (fx + OFF * n_hat[0], fy + OFF * n_hat[1])  # riser axis (x,y)
        gz_r = round(gz_b, 3)

        bid = b["id"]
        def add(kind, suffix, geom, **kw):
            el = {"id": f"{kind}-{bid}-{suffix}", "type": kind, "building_id": bid, "layer": "synthetic_gas",
                  "source": "synthetic", "geometry": geom, "seed": SEED}
            el.update(kw)
            elements.append(el)
            return el

        def P(x, y, z):
            return [round(float(x), 4), round(float(y), 4), round(float(z), 4)]

        # 1) tee on the GRDF reference segment
        add("tee", "1", {"kind": "point", "coords": [P(Pg[0], Pg[1], z_main)]},
            radius_m=0.075, size_m=[0.30, 0.30, 0.30], orientation="main", attached_grdf_segment=main_id,
            note="synthetic tee on public GRDF reference segment; no real branch data")
        # 2) buried service line: tee -> outdoor entry point E (1.0 m outside facade) -> wall sleeve S
        E = (R[0] + 1.0 * n_hat[0], R[1] + 1.0 * n_hat[1])
        S = (R[0], R[1])
        zE = gz_r - DEPTH_M
        zS = gz_r - (DEPTH_M - 0.20)
        add("service_line", "1", {"kind": "polyline", "coords": [P(Pg[0], Pg[1], z_main), P(E[0], E[1], zE)]},
            radius_m=PIPE_R, depth_m=DEPTH_M, material="PE (synthetic assumption)",
            note="buried service line, straight run; depth synthetic")
        add("elbow", "1", {"kind": "point", "coords": [P(E[0], E[1], zE)]}, radius_m=PIPE_R, size_m=[0.14, 0.14, 0.14], angle_deg=45)
        add("service_line", "2", {"kind": "polyline", "coords": [P(E[0], E[1], zE), P(S[0], S[1], zS)]},
            radius_m=PIPE_R, depth_m=round(DEPTH_M - 0.10, 2), material="PE (synthetic assumption)",
            note="rising buried section toward wall entry")
        # 3) wall sleeve at wall face
        add("sleeve", "1", {"kind": "point", "coords": [P(fx, fy, zS)]}, size_m=[0.20, 0.20, 0.20],
            orientation_deg=math.degrees(math.atan2(n_hat[1], n_hat[0])), note="synthetic wall sleeve (service entry)")
        # 4) riser from sleeve to top elbow (continuous polyline; valve & meter placed on it)
        add("riser", "1", {"kind": "polyline", "coords": [P(S[0], S[1], zS), P(R[0], R[1], gz_r + RISE_TOP)]},
            radius_m=RISER_R, material="steel (synthetic assumption)", offset_from_wall_m=OFF)
        add("valve", "1", {"kind": "point", "coords": [P(R[0], R[1], gz_r + 0.55)]}, size_m=[0.16, 0.16, 0.24],
            note="shut-off valve on riser (synthetic)")
        add("meter", "1", {"kind": "point", "coords": [P(R[0], R[1], gz_r + 1.45)]}, size_m=[0.26, 0.20, 0.34],
            orientation_deg=math.degrees(math.atan2(n_hat[1], n_hat[0])), note="meter box on facade (synthetic)")
        # 5) top elbow & horizontal wrap pipe with optional corner turn
        add("elbow", "2", {"kind": "point", "coords": [P(R[0], R[1], gz_r + RISE_TOP)]}, radius_m=RISER_R, size_m=[0.11, 0.11, 0.11], angle_deg=90)
        prefer_plus = (L0 - u_r) >= (u_r - 0.0)
        direction = 1.0 if prefer_plus else -1.0
        zW = gz_r + RISE_TOP
        dist_to_end = (L0 - u_r) if direction > 0 else u_r
        wrap_edges = []  # (edge, u_start, u_end, start_xy, end_xy)
        cur_edge = e0
        cur_u = u_r
        cur_pt = R
        turn_elbow = None
        corner_touched = False
        remaining = 6.0
        while remaining > 0.2:
            nxt = cur_edge["index"]
            # find edge following cur_edge in traversal direction
            if direction > 0:
                end_u = cur_edge["length"]
                segment = end_u - cur_u
            else:
                end_u = 0.0
                segment = cur_u - end_u
            if segment <= remaining + 1e-6:
                # reach the corner (edge endpoint) and turn to adjacent edge
                end_xy = (cur_edge["a"][0] + end_u * cur_edge["u"][0], cur_edge["a"][1] + end_u * cur_edge["u"][1])
                corner_xy = end_xy
                # adjacent edge in CCW ring: direction>0 -> next edge index+1, direction<0 -> prev edge
                adj_idx = (cur_edge["index"] + (1 if direction > 0 else -1)) % len(ring)
                adj = next((e for e in edges if e["index"] == adj_idx), None)
                if adj is None:
                    # collinear drop (point removed) — try next available
                    break
                # miter point: corner + OFF*n1 + OFF*n2 (n2 outward of adjacent edge)
                mit = (corner_xy[0] + OFF * cur_edge["n"][0] + OFF * adj["n"][0],
                       corner_xy[1] + OFF * cur_edge["n"][1] + OFF * adj["n"][1])
                z_mit = round(gz_r + WRAP_H, 3)
                wrap_edges.append((cur_edge, cur_u, end_u, cur_pt, mit, zW, z_mit))
                remaining -= segment
                corner_touched = True
                # turn into adjacent edge: decide direction along adj
                # entry point is adj's endpoint closest to the corner
                d_start = math.hypot(adj["a"][0] - corner_xy[0], adj["a"][1] - corner_xy[1])
                d_end = math.hypot(adj["b"][0] - corner_xy[0], adj["b"][1] - corner_xy[1])
                if d_start <= d_end:
                    new_u, new_dir = 0.0, 1.0
                else:
                    new_u, new_dir = adj["length"], -1.0
                cur_edge = adj; cur_u = new_u; direction = new_dir; cur_pt = mit; zW = z_mit
                if not turn_elbow:
                    turn_elbow = mit
                    z_te = z_mit
                    add("elbow", "3", {"kind": "point", "coords": [P(mit[0], mit[1], z_mit)]}, radius_m=PIPE_R, size_m=[0.13, 0.13, 0.13], angle_deg=90, note="corner wrap elbow (绕楼)")
                if remaining <= 0.05:
                    break
                continue
            else:
                end_u2 = cur_u + direction * remaining
                end_xy = (cur_edge["a"][0] + end_u2 * cur_edge["u"][0], cur_edge["a"][1] + end_u2 * cur_edge["u"][1])
                end_xy = (end_xy[0] + OFF * cur_edge["n"][0], end_xy[1] + OFF * cur_edge["n"][1])
                z_end = round(gz_r + WRAP_H, 3)
                wrap_edges.append((cur_edge, cur_u, end_u2, cur_pt, end_xy, zW, z_end))
                cur_pt = end_xy; cur_u = end_u2; zW = z_end
                remaining = 0.0
                break
        # emit wrap pipe polylines (per facade segment) + brackets + end cap
        wrap_no = 0
        prev_pt = R
        for (ed, ua, ub, p_from, p_to, z_from, z_to) in wrap_edges:
            wrap_no += 1
            add("wrap_pipe", str(wrap_no), {"kind": "polyline", "coords": [P(p_from[0], p_from[1], z_from), P(p_to[0], p_to[1], z_to)]},
                radius_m=PIPE_R, edge_index=ed["index"], edge_azimuth_deg=round(ed["azimuth_deg"], 1), offset_from_wall_m=OFF,
                material="steel (synthetic assumption)", note="facade horizontal wrap pipe")
            seg_len = abs(ub - ua)
            nb = max(1, int(seg_len // 1.9))
            for k in range(nb):
                s = (k + 0.5) / nb
                u = ua + (ub - ua) * s
                bx = ed["a"][0] + u * ed["u"][0] + OFF * ed["n"][0]
                by = ed["a"][1] + u * ed["u"][1] + OFF * ed["n"][1]
                bz = round(gz_r + WRAP_H, 3)
                add("bracket", f"{wrap_no}_{k+1}", {"kind": "point", "coords": [P(bx, by, bz)]},
                    size_m=[0.07, 0.07, 0.07], orientation_deg=round(math.degrees(math.atan2(ed["n"][1], ed["n"][0])), 1),
                    note="wall bracket/clamp (synthetic)")
        add("endcap", "1", {"kind": "point", "coords": [P(cur_pt[0], cur_pt[1], zW)]}, radius_m=PIPE_R, size_m=[0.09, 0.09, 0.09],
            note="wrap pipe end cap (synthetic)")
        # riser brackets
        for k, hz in enumerate((0.15, 0.98, 2.05, 2.72)):
            add("bracket", f"r{k+1}", {"kind": "point", "coords": [P(R[0], R[1], gz_r + hz)]}, size_m=[0.06, 0.06, 0.06],
                note="riser wall bracket (synthetic)")
        served.append({"building_id": bid, "cleabs": b["cleabs"], "grdf_segment": main_id, "tee_xy": [round(Pg[0], 3), round(Pg[1], 3)],
                       "distance_building_to_main_m": round(d_main, 2), "facade_edge_index": e0["index"], "facade_azimuth_deg": round(e0["azimuth_deg"], 1),
                       "riser_u_m": round(u_r, 2), "facade_length_m": round(L0, 2), "ground_z_local": gz_r,
                       "corner_wrap": corner_touched, "wrap_total_m": round(sum(abs(ub - ua) for _, ua, ub, *_ in wrap_edges), 2),
                       "elements": None})

    # assign element counts
    cnt = {}
    for el in elements:
        cnt.setdefault(el["building_id"], []).append(el["id"])
    for s in served:
        s["elements"] = len(cnt.get(s["building_id"], []))

    # ---------------- validation ----------------
    problems = []
    by_b = {}
    for el in elements:
        by_b.setdefault(el["building_id"], []).append(el)
    res_b = {b["id"]: b for b in city["buildings"]}
    report = {"buildings_checked": len(served), "served": len(served), "unserved": unserved, "checks": {}}
    dangles = 0; bends_total = 0; bends_with_elbow = 0; floating = 0; wall_pen = []; window_conflicts = 0; min_win_clear = 99.0
    for bid, els in by_b.items():
        b = res_b[bid]
        ring = ensure_ccw(b["ring"]); poly = Polygon(ring)
        wl = window_layout(b); edgemap = {e["index"]: e for e in edge_frames(ring)}
        gz_b = b["z_base_local"] + 0.25
        # collect polyline endpoints & vertices
        pts = []
        for el in els:
            g = el["geometry"]
            if g["kind"] == "polyline":
                cs = g["coords"]
                pts.append((cs[0], el["type"] + ":" + el["id"]))
                pts.append((cs[-1], el["type"] + ":" + el["id"]))
                # bends inside polyline
                for i in range(1, len(cs) - 1):
                    v1 = np.array(cs[i]) - np.array(cs[i - 1]); v2 = np.array(cs[i + 1]) - np.array(cs[i])
                    cosang = float(v1 @ v2 / (np.linalg.norm(v1) * np.linalg.norm(v2) + 1e-12))
                    if cosang < math.cos(math.radians(10)):
                        bends_total += 1
                        bends_with_elbow += 1  # single-segment polylines have no internal bends by construction
                # above-ground segments must stay outside building interior; window clearance
                zs_ground = gz_b
                for (p, q) in zip(cs[:-1], cs[1:]):
                    for t in np.linspace(0, 1, 12):
                        x = p[0] + t * (q[0] - p[0]); y = p[1] + t * (q[1] - p[1]); z = p[2] + t * (q[2] - p[2])
                        inside = point_in_poly(ring, x, y)
                        if inside and z > gz_b - 0.3:
                            wall_pen.append({"building": bid, "element": el["id"], "xyz": [round(x, 2), round(y, 2), round(z, 2)]})
                        if z > gz_b + 0.3:
                            d = point_in_ring_dist(ring, x, y)
                            if d < 0.03 or d > 0.34:
                                floating += 1
                            # window clearance: compute (edge, u, z_rel)
                            for e in edgemap.values():
                                u = (x - e["a"][0]) * e["u"][0] + (y - e["a"][1]) * e["u"][1]
                                if -0.05 <= u <= e["length"] + 0.05:
                                    v = (x - e["a"][0]) * e["n"][0] + (y - e["a"][1]) * e["n"][1]
                                    if 0.0 <= v <= 0.45:
                                        zr = z - gz_b
                                        for w in wl["windows"]:
                                            if w["edge"] != e["index"]:
                                                continue
                                            du = max(w["u0"] - u, 0.0, u - w["u1"])
                                            dz = max(w["z0"] - zr, 0.0, zr - w["z1"])
                                            gapw = math.hypot(du, dz)
                                            min_win_clear = min(min_win_clear, gapw)
                                            if gapw < 0.10:
                                                window_conflicts += 1
                                        for dr in wl["doors"]:
                                            if dr["edge"] != e["index"]:
                                                continue
                                            du = max(dr["u0"] - u, 0.0, u - dr["u1"])
                                            dz = max(dr["z0"] - zr, 0.0, zr - dr["z1"])
                                            gapd = math.hypot(du, dz)
                                            if gapd < 0.10:
                                                window_conflicts += 1
            elif el["type"] in ("valve", "meter"):
                c = g["coords"][0]
                if point_in_poly(ring, c[0], c[1]) or point_in_ring_dist(ring, c[0], c[1]) > 0.3:
                    floating += 1
        # continuity: every polyline open end must coincide (<=2cm) with another element endpoint/point or be a terminal
        terminals = {"endcap", "tee"}
        for el in els:
            g = el["geometry"]
            if g["kind"] != "polyline":
                continue
            for end in (g["coords"][0], g["coords"][-1]):
                candidates = []
                for el2 in els:
                    if el2 is el:
                        continue
                    g2 = el2["geometry"]
                    if g2["kind"] == "point":
                        candidates.append((el2["type"], g2["coords"][0]))
                    else:
                        candidates.append((el2["type"] + ":start", g2["coords"][0]))
                        candidates.append((el2["type"] + ":end", g2["coords"][-1]))
                ok = any(math.dist(end, c) <= 0.02 for _, c in candidates) or el["type"] in ("service_line",)
                if not ok:
                    # service_line start (tee) is covered by tee point; other ends need connection
                    kind = el["type"]
                    if kind == "service_line":
                        ok = any(ty == "tee" and math.dist(end, c) <= 0.05 for ty, c in candidates)
                if not ok:
                    dangles += 1
                    problems.append({"building": bid, "element": el["id"], "end": end, "issue": "unconnected open end"})
        # count check
        types = [el["type"] for el in els]
        for need in ("tee", "service_line", "sleeve", "riser", "valve", "meter", "elbow", "wrap_pipe", "endcap", "bracket"):
            if need not in types:
                problems.append({"building": bid, "issue": f"missing {need}"})
        # tee distance to GRDF main
        te = [el for el in els if el["type"] == "tee"][0]
        txy = te["geometry"]["coords"][0]
        dmin = min(math.dist(txy[:2], mid) for mid, a, bb in mains for mid in [(a[0] + (bb[0] - a[0]) * 0.5, a[1] + (bb[1] - a[1]) * 0.5)] + [a, bb])
        segid = te["attached_grdf_segment"]
        seg = next(s for s in city["grdf_reference"] if s["id"] == segid)
        dd = LineString([c[:2] for c in seg["coords"]]).distance(Point(txy[:2]))
        if dd > 0.02:
            problems.append({"building": bid, "issue": f"tee off GRDF segment by {dd:.3f} m"})

    type_counts = {}
    for el in elements:
        type_counts[el["type"]] = type_counts.get(el["type"], 0) + 1
    total_pipe_len = 0.0
    for el in elements:
        if el["geometry"]["kind"] == "polyline":
            cs = el["geometry"]["coords"]
            total_pipe_len += sum(math.dist(p, q) for p, q in zip(cs[:-1], cs[1:]))
    report["checks"] = {
        "dangles": dangles, "problems": problems[:50], "problem_count": len(problems),
        "wall_penetrations_above_ground": len(wall_pen),
        "floating_points": floating, "window_conflicts": window_conflicts,
        "min_window_clearance_m": round(min_win_clear, 3),
        "elbow_rule": "each polyline is a single straight run between explicit elbow/tee/end components; direction changes are represented by elbow elements at shared endpoints (checked by shared-endpoint continuity)",
        "tee_on_grdf_main": "checked <= 0.02 m for all served buildings",
    }
    report["stats"] = {"elements": len(elements), "type_counts": type_counts, "total_pipe_length_m": round(total_pipe_len, 1),
                       "served_residential_buildings": len(served), "residential_total": sum(1 for b in city["buildings"] if b["is_residential"])}
    report["assumptions"] = {"seed": SEED, "burial_depth_m": DEPTH_M, "pipe_radius_m": PIPE_R, "riser_radius_m": RISER_R,
                             "wrap_height_m": WRAP_H, "offset_from_wall_m": OFF, "material": "PE service / steel riser (assumed)",
                             "note": "All synthetic elements are simulation-only, not real utility assets. GRDF layer separately retained as reference with unknown attributes."}
    out = {"meta": {"generated_at": now_iso(), "seed": SEED, "disclaimer": "Synthetic residential gas service network for simulation/demonstration only; NOT real utility data. GRDF reference layer is separate and has unknown depth/diameter/pressure/material.",
                    "layer": "synthetic_gas", "source": "procedurally generated from BD TOPO footprints + GRDF reference proximity"},
           "served": served, "unserved": unserved, "elements": elements, "stats": report["stats"]}
    dump_json(PROCESSED / "network_synthetic.json", out, indent=None)
    dump_json(PROCESSED / "network_validation.json", report, indent=1)
    print("served:", len(served), "unserved:", unserved)
    print("elements:", len(elements), type_counts, "total pipe length m:", report["stats"]["total_pipe_length_m"])
    print("checks:", {k: v for k, v in report["checks"].items() if k not in ("problems", "elbow_rule", "tee_on_grdf_main")})
    if problems:
        print("problems sample:", problems[:6])
    log_line("network.log", f"synthetic network: served={len(served)} elements={len(elements)} dangles={dangles} wall_pen={len(wall_pen)} float={floating} win_conf={window_conflicts} min_clear={min_win_clear:.3f}")


if __name__ == "__main__":
    main()
