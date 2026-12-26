"""Deterministic city patrol simulation for the Lyon Vaise digital twin.

This is NOT the leak-search algorithm owned by the other development line and
does NOT touch its code. It produces a simulated mission recording (poses,
lidar-like facade hits, tracer readings, coverage, demo candidates) so that the
ground station can exercise live streaming, replay, reconnect/resume, layer
toggles and exports against the real city geometry.

Truth (synthetic source positions) lives ONLY in mission meta for the optional
offline truth layer; it is never used to steer the simulated vehicle.
"""
from __future__ import annotations

import heapq
import math
import random
import sys
import time
from pathlib import Path

import numpy as np
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union
from shapely.prepared import prep

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from citygeom import ensure_ccw, edge_frames  # noqa: E402
from common import PROCESSED, MISSIONS, dump_json, load_json, now_iso  # noqa: E402

WIND = (0.90, -0.35)  # m/s (blowing toward ENE)
SPEED = 3.0           # m/s cruise
DT = 0.2              # s, 5 Hz
CRUISE_AGL = 10.0     # m above local terrain


def terrain_fn(city):
    grid = city["terrain"]; g = grid["grid"]; z = np.array(grid["z"], float); oz = city["meta"]["origin"]["altitude_m"]
    def zrel(x, y):
        fx = min(max((x - g["x_min"]) / (g["x_max"] - g["x_min"]) * (g["nx"] - 1), 0), g["nx"] - 1.000001)
        fy = min(max((y - g["y_min"]) / (g["y_max"] - g["y_min"]) * (g["ny"] - 1), 0), g["ny"] - 1.000001)
        ix, iy = int(fx), int(fy); tx, ty = fx - ix, fy - iy
        return float((1 - tx) * (1 - ty) * z[iy, ix] + tx * (1 - ty) * z[iy, ix + 1] + (1 - tx) * ty * z[iy + 1, ix] + tx * ty * z[iy + 1, ix + 1] - oz)
    return zrel


# ---------------------------------------------------------------- path planning
class Planner:
    def __init__(self, buildings, cell=5.0, half=145.0, buffer=2.6):
        self.cell = cell; self.half = half
        self.polys = [Polygon(ensure_ccw(b["ring"])) for b in buildings]
        self.obst = [p.buffer(buffer) for p in self.polys]
        self.union = unary_union(self.obst)
        self.prep = prep(self.union)
        self.n = int(round(2 * half / cell)) + 1
        self.xs = [-half + i * cell for i in range(self.n)]
        self.free = np.ones((self.n, self.n), dtype=bool)
        for i, x in enumerate(self.xs):
            for j, y in enumerate(self.xs):
                if self.union.contains(Point(x, y)):
                    self.free[i, j] = False
        # keep a margin from boundary
        self.free[0, :] = False; self.free[-1, :] = False; self.free[:, 0] = False; self.free[:, -1] = False

    def idx(self, x, y):
        i = int(round((x + self.half) / self.cell)); j = int(round((y + self.half) / self.cell))
        return max(0, min(self.n - 1, i)), max(0, min(self.n - 1, j))

    def nearest_free(self, x, y):
        i0, j0 = self.idx(x, y)
        best = None
        for rad in range(0, 12):
            for i in range(i0 - rad, i0 + rad + 1):
                for j in range(j0 - rad, j0 + rad + 1):
                    if 0 <= i < self.n and 0 <= j < self.n and self.free[i, j]:
                        d = (self.xs[i] - x) ** 2 + (self.xs[j] - y) ** 2
                        if best is None or d < best[0]:
                            best = (d, i, j)
            if best:
                return best[1], best[2]
        return None

    def astar(self, a, b):
        sa = self.nearest_free(*a); sb = self.nearest_free(*b)
        if sa is None or sb is None:
            return []
        start = sa; goal = sb
        openq = [(0.0, start)]
        gs = {start: 0.0}
        came = {}
        while openq:
            _, cur = heapq.heappop(openq)
            if cur == goal:
                break
            ci, cj = cur
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    if di == 0 and dj == 0:
                        continue
                    ni, nj = ci + di, cj + dj
                    if not (0 <= ni < self.n and 0 <= nj < self.n) or not self.free[ni, nj]:
                        continue
                    if di != 0 and dj != 0 and (not self.free[ci + di, cj] or not self.free[ci, cj + dj]):
                        continue  # no corner cutting
                    step = math.hypot(di, dj)
                    ng = gs[cur] + step
                    if ng < gs.get((ni, nj), 1e18):
                        gs[(ni, nj)] = ng
                        came[(ni, nj)] = cur
                        h = math.hypot(ni - goal[0], nj - goal[1])
                        heapq.heappush(openq, (ng + h * 1.001, (ni, nj)))
        if goal not in came and goal != start:
            return []
        cells = [goal]
        while cells[-1] != start:
            cells.append(came[cells[-1]])
        cells.reverse()
        return [(self.xs[i], self.xs[j]) for i, j in cells]

    def los(self, a, b):
        return not self.prep.intersects(LineString([a, b]))

    def smooth(self, pts):
        if len(pts) <= 2:
            return pts
        out = [pts[0]]; i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not self.los(pts[i], pts[j]):
                j -= 1
            out.append(pts[j]); i = j
        return out


WAYPOINTS = [(-22, -42), (-34, 24), (-14, 78), (14, 140), (72, 152), (132, 134), (138, 64),
             (104, 12), (66, -16), (46, -52), (62, -112), (112, -138), (142, -104), (104, -52), (58, -44), (-22, -42)]


def build_route(city, pl):
    route = []
    for a, b in zip(WAYPOINTS[:-1], WAYPOINTS[1:]):
        seg = pl.astar(a, b)
        if not seg:
            seg = [pl.nearest_free(*a)[::-1], pl.nearest_free(*b)[::-1]]
        seg = pl.smooth(seg)  # string-pull each leg separately (keeps waypoint anchors, avoids loop collapse)
        if route and seg and math.hypot(route[-1][0] - seg[0][0], route[-1][1] - seg[0][1]) < 1e-6:
            seg = seg[1:]
        route.extend(seg)
    return route


def build_mission(seed=20261222, out_path=None):
    t_start = time.time()
    rng = random.Random(seed)
    city = load_json(PROCESSED / "city_local.json")
    net = load_json(PROCESSED / "network_synthetic.json")
    zrel = terrain_fn(city)
    buildings = city["buildings"]
    bmap = {b["id"]: b for b in buildings}
    pl = Planner(buildings)
    route = build_route(city, pl)
    # resample route at speed/5Hz
    cum = [0.0]
    for a, b in zip(route[:-1], route[1:]):
        cum.append(cum[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    total = cum[-1]
    nframes = int(total / (SPEED * DT))
    print(f"route pts={len(route)} length={total:.1f} m frames={nframes}")

    # facade bins
    bins = []  # dict: key, bid, edge, u, z, p(np), n(np), ubin, zbin
    bin_index = {}
    for b in buildings:
        ring = ensure_ccw(b["ring"]); edges = edge_frames(ring)
        gz = b["z_base_local"] + 0.25
        ztop = b["z_top_local"] - 0.3
        for e in edges:
            if e["length"] < 1.2:
                continue
            nu = max(1, int(e["length"] / 1.0))
            nz = max(1, int((ztop - gz) / 1.5))
            for ui in range(nu):
                u = (ui + 0.5) * e["length"] / nu
                for zi in range(nz):
                    z = gz + (zi + 0.5) * (ztop - gz) / nz
                    px = e["a"][0] + u * e["u"][0] + 0.02 * e["n"][0]
                    py = e["a"][1] + u * e["u"][1] + 0.02 * e["n"][1]
                    key = f"{b['id']}|{e['index']}|{ui}|{zi}"
                    rec = {"key": key, "bid": b["id"], "edge": e["index"], "u": u, "z": z, "p": (px, py, z),
                           "n": (e["n"][0], e["n"][1]), "ui": ui, "zi": zi}
                    bin_index[key] = len(bins); bins.append(rec)
    total_bins = len(bins)
    bins_by_b = {}
    for rec in bins:
        bins_by_b.setdefault(rec["bid"], []).append(rec)
    print("facade bins:", total_bins)

    # pipe points per building (from synthetic network) for lidar hits & candidate positions
    pipe_pts = {}
    for el in net["elements"]:
        g = el["geometry"]
        pts = g["coords"] if g["kind"] == "polyline" else [g["coords"][0]]
        if el["type"] in ("bracket",):
            continue
        pipe_pts.setdefault(el["building_id"], []).extend([tuple(p) for p in pts])

    # truth sources (synthetic leak demo): two residential wrap-pipe / riser points
    served = sorted([s for s in net["served"]], key=lambda s: s["building_id"])
    wrap_els = [e for e in net["elements"] if e["type"] == "wrap_pipe"]
    def end_of(el):
        return tuple(el["geometry"]["coords"][-1]) if el["geometry"]["kind"] == "polyline" else tuple(el["geometry"]["coords"][0])
    # truth sources: one wrap-pipe point in the north cluster and one in the south cluster, away from the boundary
    def _in_window(el, lim=120):
        c = el["geometry"]["coords"][0]
        return abs(c[0]) < lim and abs(c[1]) < lim and el["building_id"] not in ("B01",)
    north = [e for e in wrap_els if _in_window(e) and e["geometry"]["coords"][-1][1] > 0]
    south = [e for e in wrap_els if _in_window(e) and e["geometry"]["coords"][-1][1] < 0]
    src_el1 = sorted(north, key=lambda e: e["id"])[0]
    src_el2 = sorted(south, key=lambda e: e["id"])[0]
    truth_sources = [
        {"id": "S1", "building_id": src_el1["building_id"], "element": src_el1["id"], "pos": list(end_of(src_el1)), "strength": 1.0},
        {"id": "S2", "building_id": src_el2["building_id"], "element": src_el2["id"], "pos": list(end_of(src_el2)), "strength": 0.75},
    ]
    wind_mag = math.hypot(*WIND); wu = (WIND[0] / wind_mag, WIND[1] / wind_mag)
    wv = (-wu[1], wu[0])

    def concentration(x, y):
        c = 0.0
        for s in truth_sources:
            dx = x - s["pos"][0]; dy = y - s["pos"][1]
            along = dx * wu[0] + dy * wu[1]
            lat = dx * wv[0] + dy * wv[1]
            if along < 0.0:
                along = 0.0
            sig = 0.65 + 0.16 * along
            c += s["strength"] * 2.1 / (1.0 + 0.06 * along) * math.exp(-(lat * lat) / (2 * sig * sig)) * math.exp(-along / 55.0)
        return c

    polygons = {b["id"]: Polygon(ensure_ccw(b["ring"])) for b in buildings}
    buf = {b["id"]: polygons[b["id"]].buffer(0.25) for b in buildings}
    prepared_buf = {k: prep(v) for k, v in buf.items()}

    frames = []
    observed = set()
    seen_pipe = set()
    cand = {}  # building_id -> candidate
    survey_extent = {}  # (bid, edge) -> [umin, umax, zmin, zmax]
    events = [{"t": 0.0, "type": "takeoff", "label": "起飞（仿真）"}]
    tracer_state = 0.0
    last_scan_t = -10.0
    # frames
    dist_acc = 0.0
    for k in range(nframes + 1):
        s = min(total, k * SPEED * DT)
        # find position along route
        lo, hi = 0, len(cum) - 1
        while lo < hi - 1:
            mid = (lo + hi) // 2
            if cum[mid] <= s:
                lo = mid
            else:
                hi = mid
        seg = cum[hi] - cum[lo] or 1e-9
        f = (s - cum[lo]) / seg
        x = route[lo][0] + f * (route[hi][0] - route[lo][0])
        y = route[lo][1] + f * (route[hi][1] - route[lo][1])
        # lookahead for heading
        s2 = min(total, s + 0.6)
        lo2, hi2 = lo, hi
        # simple: use direction to next few points
        j = min(len(route) - 1, hi + 1)
        hx = route[j][0] - route[lo][0]; hy = route[j][1] - route[lo][1]
        if abs(hx) + abs(hy) < 1e-6:
            hx, hy = 1.0, 0.0
        yaw = math.degrees(math.atan2(hy, hx))
        z = zrel(x, y) + CRUISE_AGL + 0.25 * math.sin(k * 0.11)
        t = round(k * DT, 2)
        vel = [round(math.cos(math.radians(yaw)) * SPEED, 2), round(math.sin(math.radians(yaw)) * SPEED, 2), 0.0]
        if k == nframes:
            vel = [0.0, 0.0, 0.0]

        # ---- facade hits
        new_pts = []
        near = []
        for b in buildings:
            cx, cy = b["centroid"]
            if (cx - x) ** 2 + (cy - y) ** 2 < 42 ** 2:
                near.append(b["id"])
        hits = 0
        along_xy = 26.0 if k % 2 == 0 else 26.0
        near_set = set(near)
        for bid in near:
            z_lo = z - 9.0; z_hi = z + 6.0
            for rec in bins_by_b.get(bid, ()):
                if rec["key"] in observed:
                    continue
                px, py, pz = rec["p"]
                dx = px - x; dy = py - y
                dist = math.hypot(dx, dy)
                if dist < 1.2 or dist > 24.0:
                    continue
                if pz < z_lo or pz > z_hi:
                    continue
                nx, ny = rec["n"]
                if dx * nx + dy * ny < 0.30 * dist:
                    continue  # back side or grazing
                # line of sight blocked by other buildings?
                blocked = False
                mx = (x + px) / 2; my = (y + py) / 2
                for ob_id in near_set:
                    if ob_id == bid:
                        continue
                    bx, by = bmap[ob_id]["centroid"]
                    if abs(bx - mx) > 32 or abs(by - my) > 32:
                        continue
                    if prepared_buf[ob_id].intersects(LineString([(x, y), (px, py)])):
                        blocked = True; break
                if blocked:
                    continue
                observed.add(rec["key"])
                # jitter to simulated noise
                jx = rng.gauss(0, 0.03); jz = rng.gauss(0, 0.03)
                new_pts.append([round(px + jx * nx, 3), round(py + jx * ny, 3), round(pz + jz, 3), 1])
                hits += 1
                key = (bid, rec["edge"])
                ext = survey_extent.get(key)
                if ext is None:
                    survey_extent[key] = [rec["u"] - 0.5, rec["u"] + 0.5, pz - 0.75, pz + 0.75]
                else:
                    ext[0] = min(ext[0], rec["u"] - 0.5); ext[1] = max(ext[1], rec["u"] + 0.5)
                    ext[2] = min(ext[2], pz - 0.75); ext[3] = max(ext[3], pz + 0.75)
        # ---- pipe hits (new only)
        for bid in near:
            for pp in pipe_pts.get(bid, []):
                key = (bid, round(pp[0], 1), round(pp[1], 1), round(pp[2], 1))
                if key in seen_pipe:
                    continue
                if math.hypot(pp[0] - x, pp[1] - y) < 19.0 and abs(pp[2] - z) < 7.0:
                    seen_pipe.add(key)
                    new_pts.append([round(pp[0], 3), round(pp[1], 3), round(pp[2], 3), 2])
        # ---- ground samples every 3rd frame (simulated lidar ground returns)
        if k % 3 == 0:
            for a in range(0, 360, 60):
                r = 7.0 + 3.0 * ((a // 60) % 3)
                gx_ = x + r * math.cos(math.radians(a + yaw)); gy_ = y + r * math.sin(math.radians(a + yaw))
                if abs(gx_) < 155 and abs(gy_) < 155:
                    new_pts.append([round(gx_, 3), round(gy_, 3), round(zrel(gx_, gy_) + 0.05, 3), 0])

        # ---- tracer reading (first-order lag + noise)
        raw = concentration(x, y)
        tracer_state += (raw - tracer_state) * 0.35
        reading = max(0.0, tracer_state + rng.gauss(0, 0.004))
        if reading > 0.085 and (t - last_scan_t) > 1.5:
            last_scan_t = t
            events.append({"t": t, "type": "tracer_peak", "label": f"示踪读数峰 {reading:.3f}"})
        # ---- demo candidates: nearest synthetic pipe point of nearest served building
        if reading > 0.085:
            best_b = None
            for s in served:
                b = bmap[s["building_id"]]
                d = math.hypot(b["centroid"][0] - x, b["centroid"][1] - y)
                if d < 34 and (best_b is None or d < best_b[0]):
                    best_b = (d, s["building_id"])
            if best_b:
                bid = best_b[1]
                # nearest synthetic pipe point to the drone (weak proxy for source location)
                cands = pipe_pts.get(bid, [])
                if cands:
                    near_pt = min(cands, key=lambda p: (p[0] - x) ** 2 + (p[1] - y) ** 2 + 0.5 * (p[2] - z) ** 2)
                    c = cand.get(bid)
                    if c is None:
                        c = {"id": f"C{len(cand)+1:02d}", "building_id": bid, "pos": [round(near_pt[0], 2), round(near_pt[1], 2), round(near_pt[2], 2)],
                             "peak": 0.0, "hits": 0, "conf": 0.0, "t_first": t, "t_last": t, "note": "演示用示踪候选（非泄漏搜索算法）"}
                        cand[bid] = c
                    if reading > c["peak"]:
                        c["peak"] = round(reading, 4)
                        c["pos"] = [round(near_pt[0], 2), round(near_pt[1], 2), round(near_pt[2], 2)]
                    c["hits"] += 1; c["t_last"] = t
                    c["conf"] = round(min(1.0, (c["peak"] / 0.75) * (0.55 + 0.45 * min(1.0, c["hits"] / 6.0))), 3)
        # ---- survey quads (delta): emit for facade extents extended this frame
        quads_added = []
        # (compute diff vs emitted snapshot kept in mission-level dict)
        # handled below through 'quad_state'
        fr = {"i": k, "t": t, "p": [round(x, 3), round(y, 3), round(z, 3)], "yaw": round(yaw, 1), "v": vel,
              "agl": round(z - zrel(x, y), 2), "tracer": round(reading, 4),
              "cov": round(len(observed) / total_bins, 4), "obs": len(observed), "tot": total_bins,
              "hits": hits}
        if new_pts:
            fr["pts"] = new_pts
        frames.append(fr)

    # survey quads progression: recompute cumulative extent at frame granularity using bins hit frame index
    # (simple approach: store frame index when each bin first observed by re-simulating is costly; instead emit final quads at end + streaming via percent)
    # We attach per-frame coverage growth by computing quads for observed bins at 25 evenly spaced checkpoints.
    for idx in range(len(frames)):
        if idx == len(frames) - 1:
            events.append({"t": frames[idx]["t"], "type": "landing", "label": "返航降落（仿真）"})
    # quads: final reconstructed facade patches from observed bins; delta by z/edge: send once when frame reaches 100%
    # For live add-a-bit behaviour we chunk quads across the last 20% of frames proportional to coverage.
    quads = []
    for (bid, edge), (u0, u1, z0, z1) in sorted(survey_extent.items()):
        quads.append([bid, edge, round(u0, 2), round(u1, 2), round(z0, 2), round(z1, 2)])
    # distribute quads linearly w.r.t. observation order (approximate: sorted by building; emit k-th quad at frame i_k)
    nq = len(quads)
    for qi, q in enumerate(quads):
        fr_i = int((qi + 1) / nq * (len(frames) - 1)) if nq else 0
        frames[fr_i].setdefault("quads", []).append(q)

    # events from candidates (when confidence first crosses thresholds)
    for bid, c in sorted(cand.items(), key=lambda kv: kv[1]["t_first"]):
        events.append({"t": c["t_first"], "type": "candidate", "label": f"示踪候选 {c['id']}（{bid}）", "candidate": c["id"]})
    events.sort(key=lambda e: e["t"])
    # candidate snapshots: cumulative list changes at frames where candidate updated; store small list every time changed
    cand_frames = {}
    for bid, c in cand.items():
        cand_frames[c["t_first"]] = True
    # simpler: store full candidates list only on final frame and on frames where t >= t_first of new candidate
    for fr in frames:
        snap = [dict(c) for c in cand.values() if c["t_first"] <= fr["t"]]
        # only include when changed from previous
        fr["_cand"] = snap if snap else []
    prev = []
    for fr in frames:
        snap = fr.pop("_cand")
        if snap != prev:
            fr["cand"] = snap
            prev = snap

    meta = {
        "id": "city_patrol_demo", "name": "Vaise 街区模拟巡检（演示）", "created_at": now_iso(), "seed": seed,
        "mode": "simulated", "dt": DT, "frames": len(frames), "duration_s": round(len(frames) * DT, 1),
        "route_length_m": round(total, 1), "speed_mps": SPEED, "cruise_agl_m": CRUISE_AGL,
        "origin": city["meta"]["origin"], "window": city["meta"]["window"],
        "wind_mps": list(WIND),
        "counts": {"frame_points": sum(len(f.get("pts", [])) for f in frames), "facade_bins_total": total_bins,
                   "facade_bins_observed": len(observed), "quads": len(quads), "candidates": len(cand)},
        "events": events,
        "truth": {"note": "合成示踪源真值，仅作离线仿真真值层（默认关闭，不参与任何控制或定位算法）", "sources": truth_sources,
                  "wind_mps": list(WIND), "model": "单阶高斯羽流稳态近似（演示用，无量纲示踪量）"},
        "candidates_final": [dict(c) for c in cand.values()],
        "disclaimer": "全部数据为本地模拟：建筑/道路/地形/GRDF 为公开真实数据，合成燃气管网与示踪读数为固定种子模拟；机载传感器点为射线投射近似，不是实飞或 Gazebo 运行结果。",
    }
    mission = {"meta": meta, "frames": frames}
    out_path = Path(out_path) if out_path else MISSIONS / "city_patrol_demo.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    dump_json(out_path, mission, indent=None)
    print(f"mission saved: {out_path} ({out_path.stat().st_size/1e6:.2f} MB) frames={len(frames)} pts={meta['counts']['frame_points']} "
          f"coverage bins={len(observed)}/{total_bins} cand={len(cand)} quads={len(quads)} elapsed={time.time()-t_start:.1f}s")
    for c in cand.values():
        print("  candidate", c["id"], c["building_id"], c["pos"], "conf", c["conf"], "peak", c["peak"], "hits", c["hits"])
    print("  truth:", [(s["id"], s["building_id"], s["pos"]) for s in truth_sources])
    return mission


if __name__ == "__main__":
    build_mission(seed=int(sys.argv[1]) if len(sys.argv) > 1 else 20261222)
