"""Step 02 — CRS validation, local ENU projection and study-area extraction.

Inputs  : data/raw/{grdf,bdtopo,rgealti}  (from step 01)
Outputs : data/processed/city_local.json   (buildings, roads, vegetation, GRDF
          reference segments, terrain grid; all in local metres)
          data/processed/preprocess_report.json
          reports/registration_overview.png
"""
from __future__ import annotations

import csv
import json
import math
import sys
from pathlib import Path

import numpy as np
from pyproj import Geod, Transformer
from shapely.geometry import LineString, MultiLineString, MultiPolygon, Polygon, box, shape

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import CONFIGS, PROCESSED, RAW, REPORTS, area_config, dump_json, load_json, log_line, now_iso

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MP

CFG = load_json(CONFIGS / "origin.json")
OX, OY, OZ = CFG["origin"]["E_m"], CFG["origin"]["N_m"], CFG["origin"]["altitude_m"]
HALF = CFG["study_area"]["size_m"][0] / 2
WIN = box(-HALF, -HALF, HALF, HALF)
T2W = Transformer.from_crs("EPSG:2154", "EPSG:4326", always_xy=True)
W2T = Transformer.from_crs("EPSG:4326", "EPSG:2154", always_xy=True)
GEOD = Geod(ellps="GRS80")

LAYER_META = load_json(RAW.parent / "metadata" / "sources.json", {}).get("layers", {})

GAS_LAYER = {
    "buildings": LAYER_META.get("bdtopo_buildings", {}),
    "roads": LAYER_META.get("bdtopo_roads", {}),
    "vegetation": LAYER_META.get("bdtopo_vegetation", {}),
    "terrain": LAYER_META.get("rge_alti", {}),
    "grdf_reference": LAYER_META.get("grdf_reference", {}),
}


def proj_geo_to_local(coords):
    """GeoJSON lon/lat(/z) -> list of [x, y] local metres."""
    out = []
    for c in coords:
        X, Y = W2T.transform(c[0], c[1])
        out.append([round(X - OX, 4), round(Y - OY, 4)])
    return out


def geom_to_local(g):
    """Shapely geometry in EPSG:4326 -> geometry projected to local ENU."""
    from shapely.ops import transform as shp_transform
    return shp_transform(lambda x, y, z=None: (W2T.transform(x, y)[0] - OX, W2T.transform(x, y)[1] - OY), g)


def ring_area(ring):
    a = 0.0
    for (x1, y1), (x2, y2) in zip(ring, ring[1:]):
        a += x1 * y2 - x2 * y1
    return abs(a) / 2


def polygons_of(geom):
    if geom.geom_type == "Polygon":
        return [geom]
    if geom.geom_type == "MultiPolygon":
        return list(geom.geoms)
    return []


def terrain_sampler(grid):
    z = np.array(grid["z"], float)
    nx, ny = grid["grid"]["nx"], grid["grid"]["ny"]
    xmin, xmax = grid["grid"]["x_min"], grid["grid"]["x_max"]
    ymin, ymax = grid["grid"]["y_min"], grid["grid"]["y_max"]
    dx = (xmax - xmin) / (nx - 1)
    dy = (ymax - ymin) / (ny - 1)

    def sample(x, y):
        fx = min(max((x - xmin) / dx, 0), nx - 1.000001)
        fy = min(max((y - ymin) / dy, 0), ny - 1.000001)
        ix, iy = int(fx), int(fy)
        tx, ty = fx - ix, fy - iy
        return float((1 - tx) * (1 - ty) * z[iy, ix] + tx * (1 - ty) * z[iy, ix + 1] + (1 - tx) * ty * z[iy + 1, ix] + tx * ty * z[iy + 1, ix + 1])

    return sample


def main():
    terrain_grid = load_json(RAW / "rgealti" / "alti_grid_31x31.json")
    sample_z = terrain_sampler(terrain_grid)
    zarr = np.array(terrain_grid["z"], float)
    terrain_rel = zarr - OZ

    # ---------------- buildings ----------------
    raw_b = load_json(RAW / "bdtopo" / "batiment.geojson")["features"]
    buildings = []
    for f in raw_b:
        p = f["properties"]
        g = geom_to_local(shape(f["geometry"]))
        if not g.intersects(WIN):
            continue
        polys = polygons_of(g)
        # keep the largest polygon as footprint, record rest as annex parts
        polys_sorted = sorted(polys, key=lambda pp: pp.area, reverse=True)
        main_poly = polys_sorted[0]
        ring = [[round(x, 4), round(y, 4)] for x, y in list(main_poly.exterior.coords)[:-1]]
        # drop duplicate closing/collinear points
        cleaned = []
        for q in ring:
            if not cleaned or (abs(q[0] - cleaned[-1][0]) > 1e-4 or abs(q[1] - cleaned[-1][1]) > 1e-4):
                cleaned.append(q)
        if len(cleaned) > 1 and abs(cleaned[0][0] - cleaned[-1][0]) < 1e-4 and abs(cleaned[0][1] - cleaned[-1][1]) < 1e-4:
            cleaned.pop()
        c = main_poly.centroid
        base_src = p.get("altitude_minimale_sol")
        top_src = p.get("altitude_maximale_toit")
        h_attr = p.get("hauteur")
        terrain_alt = sample_z(c.x, c.y)
        base_alt = float(base_src) if base_src is not None else terrain_alt
        if top_src is not None:
            top_alt = float(top_src)
        elif h_attr is not None:
            top_alt = base_alt + float(h_attr)
        else:
            top_alt = base_alt + 6.0
        height_geom = top_alt - base_alt
        height_attr = float(h_attr) if h_attr is not None else None
        h_final = max(height_geom, height_attr or 0.0, 3.0)
        height_src = "altitude_maximale_toit-altitude_minimale_sol" if top_src is not None else ("hauteur" if h_attr is not None else "default_6m")
        buildings.append({
            "id": None,
            "cleabs": p.get("cleabs"),
            "rnb": p.get("identifiants_rnb"),
            "usage": p.get("usage_1") or "未知",
            "usage2": p.get("usage_2"),
            "nature": p.get("nature"),
            "is_residential": p.get("usage_1") == "Résidentiel",
            "is_annex": p.get("usage_1") == "Annexe",
            "hauteur_attr_m": height_attr,
            "etages_attr": p.get("nombre_d_etages"),
            "logements_attr": p.get("nombre_de_logements"),
            "date_apparition": (p.get("date_d_apparition") or None),
            "materiau_murs_code": p.get("materiaux_des_murs") or None,
            "materiau_toit_code": p.get("materiaux_de_la_toiture") or None,
            "altitude_min_sol_m": float(base_src) if base_src is not None else None,
            "altitude_max_toit_m": top_src,
            "terrain_alt_m": round(terrain_alt, 2),
            "z_base_local": round(min(base_alt, terrain_alt) - 0.25 - OZ, 3),
            "z_top_local": round(top_alt - OZ, 3),
            "height_m": round(h_final, 2),
            "height_source": height_src,
            "height_geom_m": round(height_geom, 2),
            "construction_legere": bool(p.get("construction_legere")) if p.get("construction_legere") is not None else None,
            "precision_planimetrique_m": p.get("precision_planimetrique"),
            "precision_altimetrique_m": p.get("precision_altimetrique"),
            "source": "BD TOPO V3 batiment (IGN)",
            "ring": cleaned,
            "centroid": [round(c.x, 3), round(c.y, 3)],
            "bbox": [round(v, 3) for v in main_poly.bounds],
            "area_m2": round(main_poly.area, 1),
            "inside": bool(WIN.contains(main_poly)),
        })
    buildings.sort(key=lambda b: (-b["area_m2"]))
    # stable ids: residential first then other, by position (south->north, west->east)
    for i, b in enumerate(sorted(buildings, key=lambda b: (0 if b["is_residential"] else 1, b["centroid"][1], b["centroid"][0]))):
        b["id"] = f"B{i+1:02d}"
    buildings.sort(key=lambda b: b["id"])
    res = [b for b in buildings if b["is_residential"]]
    for i, b in enumerate(res):
        b["res_index"] = i + 1

    # ---------------- roads ----------------
    raw_r = load_json(RAW / "bdtopo" / "troncon_de_route.geojson")["features"]
    road_buf = box(-HALF - 25, -HALF - 25, HALF + 25, HALF + 25)
    roads = []
    for f in raw_r:
        p = f["properties"]
        g = geom_to_local(shape(f["geometry"]))
        if not g.intersects(road_buf):
            continue
        g = g.intersection(road_buf)
        if g.is_empty:
            continue
        lines = [g] if g.geom_type == "LineString" else list(getattr(g, "geoms", []))
        for ln in lines:
            if ln.geom_type != "LineString" or ln.length < 0.5:
                continue
            pos = p.get("position_par_rapport_au_sol")
            roads.append({
                "cleabs": p.get("cleabs"),
                "nature": p.get("nature"),
                "nom": p.get("nom_collaboratif_gauche") or p.get("nom_collaboratif_droite") or None,
                "largeur_attr_m": p.get("largeur_de_chaussee"),
                "voies_attr": p.get("nombre_de_voies"),
                "importance": p.get("importance"),
                "position": pos,
                "is_bridge": pos == "1",
                "is_tunnel": pos == "-1",
                "etat": p.get("etat_de_l_objet"),
                "coords": [[round(x, 3), round(y, 3)] for x, y in ln.coords],
                "length_m": round(ln.length, 2),
                "source": "BD TOPO V3 troncon_de_route (IGN)",
            })
    roads.sort(key=lambda r: (-r["length_m"]))

    # ---------------- vegetation ----------------
    raw_v = load_json(RAW / "bdtopo" / "zone_de_vegetation.geojson")["features"]
    vegetation = []
    for f in raw_v:
        p = f["properties"]
        g = geom_to_local(shape(f["geometry"]))
        if not g.intersects(WIN):
            continue
        g2 = g.intersection(box(-HALF - 5, -HALF - 5, HALF + 5, HALF + 5))
        for poly in polygons_of(g2):
            if poly.area < 4:
                continue
            vegetation.append({
                "cleabs": p.get("cleabs"), "nature": p.get("nature"),
                "ring": [[round(x, 3), round(y, 3)] for x, y in list(poly.exterior.coords)[:-1]],
                "area_m2": round(poly.area, 1),
                "source": "BD TOPO V3 zone_de_vegetation (IGN)",
            })

    # ---------------- GRDF reference segments ----------------
    grdf_path = RAW / "grdf" / "cartographie_du_reseau_grdf_en_service_69123.csv"
    grdf_win = box(-HALF - 15, -HALF - 15, HALF + 15, HALF + 15)
    segments = []
    city_count = 0
    parse_fail = 0
    with open(grdf_path, "r", encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f, delimiter=";")
        for rowno, row in enumerate(reader):
            city_count += 1
            s = row.get("geo_shape") or ""
            if not s:
                parse_fail += 1
                continue
            try:
                gj = json.loads(s.replace('""', '"'))
            except Exception:
                parse_fail += 1
                continue
            parts = []
            if gj.get("type") == "LineString":
                parts = [gj["coordinates"]]
            elif gj.get("type") == "MultiLineString":
                parts = gj["coordinates"]
            else:
                parse_fail += 1
                continue
            for part in parts:
                # fast lon/lat prefilter around study block
                if part[0][0] < 4.806 or part[0][0] > 4.816 or part[0][1] < 45.770 or part[0][1] > 45.780:
                    continue
                loc = proj_geo_to_local(part)
                ln = LineString(loc)
                if not ln.intersects(grdf_win):
                    continue
                cl = ln.intersection(grdf_win)
                segs = [cl] if cl.geom_type == "LineString" else list(getattr(cl, "geoms", []))
                for sg in segs:
                    if sg.geom_type != "LineString" or sg.length < 0.05:
                        continue
                    c = sg.centroid
                    segments.append({
                        "id": f"G{len(segments)+1:04d}",
                        "row": rowno,
                        "coords": [[round(x, 3), round(y, 3)] for x, y in sg.coords],
                        "length_m": round(sg.length, 2),
                        "centroid": [round(c.x, 3), round(c.y, 3)],
                        "etat_serv": row.get("etat_serv"),
                        "propane": row.get("propane") or None,
                        "code_insee": row.get("code_insee_administratif"),
                        "commune": row.get("nom_de_commune_administratif"),
                        "depth_m": None, "diameter_mm": None, "pressure": None, "material": None,
                        "source": "GRDF Cartographie du réseau GRDF en service (public reference)",
                    })
    seg_in = [s for s in segments if WIN.intersects(LineString(s["coords"]))]
    for i, s in enumerate(seg_in):
        s["id"] = f"G{i+1:04d}"
    total_len = sum(s["length_m"] for s in seg_in)
    total_len_in = sum(LineString(s["coords"]).intersection(WIN).length for s in seg_in)

    # ---------------- tie-point / round-trip checks ----------------
    checks = []
    # 1) roundtrip local -> WGS84 -> local on building vertices + road vertices + GRDF vertices
    samples = []
    for b in res[:6]:
        for q in b["ring"][:2]:
            samples.append(("building:" + b["id"], q[0], q[1]))
    for r in roads[:4]:
        for q in r["coords"][:2]:
            samples.append(("road:" + (r["nom"] or "unnamed"), q[0], q[1]))
    for s in seg_in[:6]:
        q = s["coords"][0]
        samples.append(("grdf:" + s["id"], q[0], q[1]))
    max_rt = 0.0
    for kind, x, y in samples:
        lon, lat = T2W.transform(OX + x, OY + y)
        X2, Y2 = W2T.transform(lon, lat)
        err = math.hypot(X2 - (OX + x), Y2 - (OY + y))
        max_rt = max(max_rt, err)
        checks.append({"kind": kind, "local": [x, y], "wgs84": [round(lon, 7), round(lat, 7)], "roundtrip_err_m": err})
    # 2) GRDF geo_point_2d vs centroid of its own geo_shape (data self-consistency)
    gp_err = []
    with open(grdf_path, "r", encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f, delimiter=";")
        for rowno, row in enumerate(reader):
            if rowno % 37:  # sample every 37th row
                continue
            try:
                gj = json.loads((row["geo_shape"] or "").replace('""', '"'))
                pts = gj["coordinates"] if gj["type"] == "LineString" else [p for part in gj["coordinates"] for p in part]
                glat, glon = map(float, row["geo_point_2d"].split(","))  # geo_point_2d is "lat, lon"
                lon, lat = glon, glat
                cx = sum(p[0] for p in pts) / len(pts); cy = sum(p[1] for p in pts) / len(pts)
                az12, az21, d = GEOD.inv(lon, lat, cx, cy)
                gp_err.append(d)
            except Exception:
                continue
    # 2b) independent vertical cross-check: BD TOPO altitude_minimale_sol vs RGE ALTI terrain at building centroid
    vz = []
    for b in buildings:
        if b["altitude_min_sol_m"] is not None:
            vz.append({"id": b["id"], "bdtopo_sol_m": b["altitude_min_sol_m"], "rge_alti_m": b["terrain_alt_m"],
                       "diff_m": round(b["altitude_min_sol_m"] - b["terrain_alt_m"], 2)})
    vdiff = np.array([v["diff_m"] for v in vz])
    # 3) geodesic check: distance between origin and east/north test points vs local metres
    geo_err = []
    for dx, dy in [(100, 0), (0, 100), (-150, -150), (150, 150)]:
        lon1, lat1 = T2W.transform(OX + dx, OY + dy)
        lon0, lat0 = T2W.transform(OX, OY)
        _, _, d = GEOD.inv(lon0, lat0, lon1, lat1)
        geo_err.append({"local_m": [dx, dy], "plan_m": round(math.hypot(dx, dy), 4), "geodesic_m": round(d, 4), "diff_m": round(d - math.hypot(dx, dy), 4)})
    conv_pts = []
    lon0, lat0 = T2W.transform(OX, OY)
    for az in (0.0, 90.0):
        lon1, lat1, _ = GEOD.fwd(lon0, lat0, az, 100.0)  # true north / true east by geodesic at origin
        X2, Y2 = W2T.transform(lon1, lat1)
        conv_pts.append([round(X2 - OX, 4), round(Y2 - OY, 4)])

    report = {
        "generated_at": now_iso(),
        "origin": {"E": OX, "N": OY, "alt": OZ, "wgs84": CFG["origin"]["lon_deg"] if "lon_deg" in CFG["origin"] else CFG["origin"]["lon"]},
        "window_local": [-HALF, -HALF, HALF, HALF],
        "buildings": {
            "raw_features_in_bbox": len(raw_b), "intersect_window": len(buildings),
            "inside_window": sum(1 for b in buildings if b["inside"]),
            "residential": len(res), "residential_with_height_attr": sum(1 for b in res if b["hauteur_attr_m"] is not None),
            "residential_heights_m": sorted(b["height_m"] for b in res),
            "residential_z_top_local": sorted(b["z_top_local"] for b in res),
            "residential_logements_sum": sum(b["logements_attr"] or 0 for b in res),
            "usage_counts": {u: sum(1 for b in buildings if b["usage"] == u) for u in sorted(set(b["usage"] for b in buildings))},
            "height_source_counts": {u: sum(1 for b in buildings if b["height_source"] == u) for u in sorted(set(b["height_source"] for b in buildings))},
            "date_apparition_missing": sum(1 for b in buildings if not b["date_apparition"]),
            "etages_missing": sum(1 for b in buildings if b["etages_attr"] is None),
            "materiau_murs_distinct_codes": sorted(set(str(b["materiau_murs_code"]) for b in buildings)),
        },
        "roads": {"features_used": len(roads), "named": sum(1 for r in roads if r["nom"]), "total_length_m": round(sum(r["length_m"] for r in roads), 1)},
        "vegetation": {"polygons": len(vegetation), "area_m2": round(sum(v["area_m2"] for v in vegetation), 1)},
        "grdf_reference": {
            "city_rows": city_count, "parse_failures": parse_fail,
            "segments_intersecting_window_buffer": len(seg_in),
            "segments_inside_window": sum(1 for s in seg_in if WIN.intersects(LineString(s["coords"]).representative_point())),
            "total_length_in_buffer_m": round(total_len, 1),
            "total_length_inside_window_m": round(total_len_in, 1),
            "etat_serv": {v: sum(1 for s in seg_in if s["etat_serv"] == v) for v in sorted(set(str(s["etat_serv"]) for s in seg_in))},
            "propane_non_null": sum(1 for s in seg_in if s["propane"]),
            "attribute_notes": "GRDF public data has no depth/diameter/pressure/material/valve/connection attributes; all left null (unknown).",
        },
        "terrain": {
            "model": "RGE ALTI grid 31x31 over [-165,165] m",
            "z_rel_min_m": round(float(terrain_rel.min()), 2), "z_rel_max_m": round(float(terrain_rel.max()), 2),
            "z_rel_mean_m": round(float(terrain_rel.mean()), 2), "z_rel_origin_m": round(sample_z(0, 0) - OZ, 2),
        },
        "checks": {
            "roundtrip_max_error_m": max_rt,
            "roundtrip_samples": len(samples),
            "grdf_geopoint_vs_shape_centroid_max_m": round(max(gp_err), 2) if gp_err else None,
            "grdf_geopoint_vs_shape_centroid_mean_m": round(float(np.mean(gp_err)), 2) if gp_err else None,
            "grdf_geopoint_samples": len(gp_err),
            "vertical_bdtopo_vs_rgealti": {"n": len(vz), "mean_diff_m": round(float(vdiff.mean()), 3), "median_diff_m": round(float(np.median(vdiff)), 3),
                                            "p95_abs_diff_m": round(float(np.percentile(np.abs(vdiff), 95)), 3), "max_abs_diff_m": round(float(np.abs(vdiff).max()), 3)},
            "local_metres_vs_geodesic": geo_err,
            "grid_north_offset_100m_true_north_m": conv_pts[0],
            "grid_north_offset_100m_true_east_m": conv_pts[1],
            "note": "Round-trip precision is numerical only; real-world positional accuracy is bounded by BD TOPO specification (planimetric ~1-5 m depending on source) and cannot be validated by round-trip.",
        },
    }

    city = {
        "meta": {
            "name": "Lyon Vaise study block", "generated_at": now_iso(),
            "origin": CFG["origin"], "local_frame": CFG["local_frame"],
            "window": [-HALF, -HALF, HALF, HALF],
            "layers": GAS_LAYER,
        },
        "terrain": terrain_grid,
        "buildings": buildings,
        "roads": roads,
        "vegetation": vegetation,
        "grdf_reference": seg_in,
    }
    dump_json(PROCESSED / "city_local.json", city, indent=None)
    dump_json(PROCESSED / "preprocess_report.json", report, indent=1)
    print(json.dumps(report["buildings"], ensure_ascii=False)[:800])
    print("roads", report["roads"], "veg", report["vegetation"])
    print("grdf", report["grdf_reference"])
    print("terrain", report["terrain"])
    print("checks", report["checks"]["roundtrip_max_error_m"], report["checks"]["grdf_geopoint_vs_shape_centroid_mean_m"], report["checks"]["local_metres_vs_geodesic"])

    # ---------------- overview plot ----------------
    fig, ax = plt.subplots(figsize=(13, 13), dpi=110)
    for v in vegetation:
        ax.add_patch(MP(v["ring"], closed=True, fc="#bfe3b0", ec="none", alpha=0.6))
    for r in roads:
        xs, ys = zip(*r["coords"])
        ax.plot(xs, ys, color="#9aa0a6", lw=1.2 + (2.0 if r["nature"] and r["nature"].startswith("Route") else 0), alpha=0.8, solid_capstyle="round")
    for s in seg_in:
        xs, ys = zip(*s["coords"])
        ax.plot(xs, ys, color="#e8710a", lw=2.0, alpha=0.95, solid_capstyle="round")
    for b in buildings:
        col = "#d6455d" if b["is_residential"] else ("#5b8def" if b["usage"] == "Commercial et services" else "#b8bcc2")
        ax.add_patch(MP(b["ring"], closed=True, fc=col, ec="#222", lw=0.5, alpha=0.72))
        if b["area_m2"] > 60:
            ax.text(b["centroid"][0], b["centroid"][1], f"{b['id']}\n{b['height_m']:.0f}m", ha="center", va="center", fontsize=5.2, color="#111")
    ax.add_patch(MP([(-HALF, -HALF), (HALF, -HALF), (HALF, HALF), (-HALF, HALF)], closed=True, fc="none", ec="#111", lw=1.6, ls="--"))
    ax.plot(0, 0, marker="+", color="k", ms=14, mew=2)
    ax.annotate("origin (0,0)\n= L93 840710, 6521090\nalt 170.34 m NGF", (0, 0), xytext=(12, -34), textcoords="offset points", fontsize=8,
                arrowprops=dict(arrowstyle="->", lw=0.8))
    # north arrow (true north differs from grid north by 1.314 deg)
    ax.annotate("", xy=(125 + 22 * math.sin(math.radians(-1.314)), 120 + 22 * math.cos(math.radians(1.314))), xytext=(125, 120),
                arrowprops=dict(arrowstyle="-|>", color="k", lw=1.8))
    ax.text(125 - 6, 143, "N (true)", fontsize=8)
    ax.annotate("", xy=(140, 140), xytext=(140, 120), arrowprops=dict(arrowstyle="-|>", color="#555", lw=1.2, ls=":"))
    ax.text(146, 141, "grid N", fontsize=7, color="#555")
    # scale bar 50 m
    ax.plot([-140, -90], [-140, -140], color="k", lw=3); ax.text(-140, -137, "0", fontsize=7); ax.text(-94, -137, "50 m", fontsize=7)
    ax.set_xlim(-HALF - 8, HALF + 8); ax.set_ylim(-HALF - 8, HALF + 8); ax.set_aspect("equal")
    ax.set_xlabel("local East x (m) — EPSG:2154 E - 840710"); ax.set_ylabel("local North y (m) — EPSG:2154 N - 6521090")
    ax.set_title("Lyon Vaise study block 300 m × 300 m — BD TOPO buildings (red=residential, blue=commercial, grey=other), GRDF public reference pipes (orange), BD TOPO roads (grey)", fontsize=10)
    from matplotlib.lines import Line2D
    ax.legend(handles=[Line2D([0], [0], color="#e8710a", lw=2, label="GRDF reference pipe (public)"),
                       MP([(0, 0)], fc="#d6455d", ec="#222", label="Résidentiel"), MP([(0, 0)], fc="#5b8def", ec="#222", label="Commercial et services"),
                       MP([(0, 0)], fc="#b8bcc2", ec="#222", label="Other / annex / undifferentiated")], loc="lower right", fontsize=8, framealpha=0.95)
    ax.grid(alpha=0.25)
    REPORTS.mkdir(parents=True, exist_ok=True)
    fig.savefig(REPORTS / "registration_overview.png", bbox_inches="tight")
    plt.close(fig)
    log_line("preprocess.log", f"preprocess done: {len(buildings)} buildings ({len(res)} residential), {len(seg_in)} GRDF segments, roundtrip {max_rt:.2e} m")
    print("saved reports/registration_overview.png")


if __name__ == "__main__":
    main()
