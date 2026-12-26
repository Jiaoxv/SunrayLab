"""Step 01 — download public reference data for the Lyon Vaise study block.

Sources
  * GRDF "Cartographie du réseau GRDF en service" (opendata.grdf.fr / data.gouv.fr),
    filtered export for INSEE 69123 (Lyon), Licence Ouverte / Etalab.
  * IGN BD TOPO V3 (batiment, troncon_de_route, zone_de_vegetation) via the
    Géoplateforme WFS, Licence Ouverte 2.0.
  * IGN RGE ALTI elevation grid via the Géoplateforme altimetry REST API.

Every download is cached (skipped when the file exists unless --refresh), and
documented in data/metadata/sources.json with URL, timestamp, size and SHA256.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import requests

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import CONFIGS, METADATA, RAW, USER_AGENT, area_config, dump_json, load_json, log_line, now_iso, sha256_file

GRDF_DATASET = "cartographie-du-reseau-grdf-en-service"
GRDF_BASE = "https://opendata.grdf.fr/api/explore/v2.1/catalog/datasets/" + GRDF_DATASET
GRDF_CSV_URL = GRDF_BASE + "/exports/csv?where=code_insee_administratif%3D%2269123%22&delimiter=%3B"
GRDF_GOUV_URL = "https://www.data.gouv.fr/api/1/datasets/" + GRDF_DATASET + "/"
WFS_URL = "https://data.geopf.fr/wfs/ows"
ALTI_URL = "https://data.geopf.fr/altimetrie/1.0/calcul/alti/rest/elevation.json"
WFS_LAYERS = {
    "buildings": "BDTOPO_V3:batiment",
    "roads": "BDTOPO_V3:troncon_de_route",
    "vegetation": "BDTOPO_V3:zone_de_vegetation",
}


def get(session, url, params=None, timeout=120, tries=5, stream=False):
    last = None
    for attempt in range(tries):
        try:
            r = session.get(url, params=params, timeout=timeout, stream=stream)
            if r.status_code in (429, 500, 502, 503, 504):
                last = f"HTTP {r.status_code}"
                time.sleep(3 + 3 * attempt)
                continue
            r.raise_for_status()
            return r
        except requests.RequestException as exc:
            last = str(exc)[:160]
            time.sleep(3 + 3 * attempt)
    raise RuntimeError(f"download failed after {tries} tries: {url} :: {last}")


def wgs84_bbox(cfg, margin_m):
    from pyproj import Transformer
    t = Transformer.from_crs("EPSG:2154", "EPSG:4326", always_xy=True)
    x0, y0 = cfg["origin"]["E_m"], cfg["origin"]["N_m"]
    half = cfg["study_area"]["size_m"][0] / 2 + margin_m
    lon0, lat0 = t.transform(x0 - half, y0 - half)
    lon1, lat1 = t.transform(x0 + half, y0 + half)
    return [lon0, lat0, lon1, lat1]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--refresh", action="store_true", help="re-download even if cached")
    args = ap.parse_args()
    cfg = load_json(CONFIGS / "origin.json")
    area = load_json(CONFIGS / "area.json")
    session = requests.Session()
    session.headers.update({"User-Agent": USER_AGENT})
    meta_path = METADATA / "sources.json"
    meta = load_json(meta_path, {"layers": {}})

    # ---------------- GRDF ----------------
    grdf_dir = RAW / "grdf"
    grdf_dir.mkdir(parents=True, exist_ok=True)
    grdf_csv = grdf_dir / "cartographie_du_reseau_grdf_en_service_69123.csv"
    if args.refresh or not grdf_csv.is_file():
        t0 = time.time()
        r = get(session, GRDF_CSV_URL, timeout=180)
        grdf_csv.write_bytes(r.content)
        print(f"GRDF csv downloaded {len(r.content)} bytes in {time.time()-t0:.1f}s")
    # total count + dataset metadata (for provenance)
    count = None
    try:
        r = get(session, GRDF_BASE + "/records", params={"where": 'code_insee_administratif="69123"', "limit": 1, "select": "code_insee_administratif"}, timeout=40)
        count = r.json().get("total_count")
    except Exception as exc:  # pragma: no cover
        print("GRDF count check failed:", exc)
    gouv = {}
    try:
        r = get(session, GRDF_GOUV_URL, timeout=40)
        d = r.json()
        gouv = {"title": d.get("title"), "license": d.get("license"), "page": d.get("page"),
                "last_update": d.get("last_update"), "organization": (d.get("organization") or {}).get("name")}
    except Exception as exc:  # pragma: no cover
        print("data.gouv metadata failed:", exc)
    nlines = sum(1 for _ in grdf_csv.open("r", encoding="utf-8-sig")) - 1
    meta["layers"]["grdf_reference"] = {
        "layer_id": "grdf_reference",
        "provider": "GRDF via opendata.grdf.fr / data.gouv.fr",
        "dataset": "Cartographie du réseau GRDF en service",
        "license": "Licence Ouverte / Open Licence (Etalab) — fr-lo",
        "attribution": "Données GRDF — Cartographie du réseau GRDF en service (opendata.grdf.fr)",
        "dataset_page": "https://www.data.gouv.fr/datasets/" + GRDF_DATASET,
        "source_dataset_page": gouv.get("page"),
        "api_base": GRDF_BASE,
        "request_url": GRDF_CSV_URL,
        "download_url": GRDF_CSV_URL,
        "filter": 'code_insee_administratif="69123" (Lyon)',
        "source_crs": "WGS84 lon/lat (EPSG:4326) GeoJSON geometry embedded in CSV (geo_shape)",
        "retrieved_at": now_iso(),
        "file": str(grdf_csv.relative_to(RAW.parents[1])).replace("\\", "/"),
        "size_bytes": grdf_csv.stat().st_size,
        "sha256": sha256_file(grdf_csv),
        "rows_csv": nlines,
        "api_total_count_city": count,
        "dataset_metadata": gouv,
        "grains": "Lyon whole city (INSEE 69123); study-area subset is clipped in step 02",
        "limitations": [
            "Reference display only: line segments without depth, diameter, pressure, material, valve or service-connection attributes (all unknown).",
            "Line-segment intersection is NOT interpreted as topological connectivity; no flow/leak inference from this layer.",
            "Records count is pipe segments, not customers."
        ],
    }
    print("GRDF rows:", nlines, "api_total:", count, "sha256:", meta["layers"]["grdf_reference"]["sha256"][:16])

    # ---------------- BD TOPO WFS ----------------
    bbox = wgs84_bbox(cfg, 180)
    bb = ",".join(f"{v:.7f}" for v in bbox)
    bd_dir = RAW / "bdtopo"
    bd_dir.mkdir(parents=True, exist_ok=True)
    for key, typename in WFS_LAYERS.items():
        out = bd_dir / f"{typename.split(':')[1]}.geojson"
        params = {
            "SERVICE": "WFS", "VERSION": "2.0.0", "REQUEST": "GetFeature",
            "TYPENAMES": typename, "COUNT": "3000", "SRSNAME": "EPSG:4326",
            "OUTPUTFORMAT": "application/json", "BBOX": bb + ",EPSG:4326",
        }
        if args.refresh or not out.is_file():
            r = get(session, WFS_URL, params=params, timeout=180)
            d = r.json()
            if d.get("type") != "FeatureCollection":
                raise RuntimeError(f"unexpected WFS response for {typename}: {r.text[:200]}")
            existing = meta["layers"].get("bdtopo_" + key, {})
            expected = existing.get("cached_features")
            if expected is not None and len(d["features"]) != expected:
                print(f"WARN {key}: feature count {len(d['features'])} differs from cached {expected}")
            out.write_bytes(r.content)
            print(f"WFS {typename}: {len(d['features'])} features, {len(r.content)} bytes")
        else:
            d = json.loads(out.read_text(encoding="utf-8"))
        meta["layers"]["bdtopo_" + key] = {
            "layer_id": "bdtopo_" + key,
            "provider": "IGN (Institut national de l'information géographique et forestière) — Géoplateforme",
            "dataset": "BD TOPO® V3 — " + typename,
            "license": "Licence Ouverte 2.0 (Etalab)",
            "attribution": "IGN — BD TOPO®",
            "dataset_page": "https://geoservices.ign.fr/bdtopo",
            "api_base": WFS_URL,
            "download_url": WFS_URL,
            "wfs_typenames": typename,
            "bbox_wgs84": bbox,
            "source_crs": "EPSG:4326 (WGS84 lon/lat, 3D coordinates: lon, lat, altitude NGF-IGN69)",
            "retrieved_at": now_iso(),
            "file": str(out.relative_to(RAW.parents[1])).replace("\\", "/"),
            "size_bytes": out.stat().st_size,
            "sha256": sha256_file(out),
            "features": len(d["features"]),
            "cached_features": len(d["features"]),
        }
        print(f"  {key}: {len(d['features'])} features, sha256 {meta['layers']['bdtopo_'+key]['sha256'][:16]}")

    # ---------------- RGE ALTI ----------------
    alti_dir = RAW / "rgealti"
    alti_dir.mkdir(parents=True, exist_ok=True)
    alti_path = alti_dir / "alti_grid_31x31.json"
    if args.refresh or not alti_path.is_file():
        from pyproj import Transformer
        t = Transformer.from_crs("EPSG:2154", "EPSG:4326", always_xy=True)
        x0, y0 = cfg["origin"]["E_m"], cfg["origin"]["N_m"]
        n = 31
        half = 165.0
        xs = [-half + 2 * half * i / (n - 1) for i in range(n)]
        ys = [-half + 2 * half * j / (n - 1) for j in range(n)]
        lons, lats = [], []
        for y in ys:
            for x in xs:
                lo, la = t.transform(x0 + x, y0 + y)
                lons.append(lo); lats.append(la)
        zs = []
        step = 62  # 31*31=961 points -> 16 requests
        for s in range(0, len(lons), step):
            lon_s = "|".join(f"{v:.7f}" for v in lons[s:s + step])
            lat_s = "|".join(f"{v:.7f}" for v in lats[s:s + step])
            r = get(session, ALTI_URL, params={"lon": lon_s, "lat": lat_s, "resource": "ign_rge_alti_wld", "zonly": "true"}, timeout=60, tries=6)
            d = r.json()
            raw = d.get("elevations", [])
            elev = [e["z"] if isinstance(e, dict) else float(e) for e in raw]
            if len(elev) != len(lons[s:s + step]):
                raise RuntimeError(f"altimetry chunk size mismatch at {s}: {len(elev)}")
            zs.extend(elev)
            time.sleep(0.3)
        grid = [zs[j * n:(j + 1) * n] for j in range(n)]
        dump_json(alti_path, {
            "resource": "ign_rge_alti_wld", "api": ALTI_URL, "unit": "m (NGF-IGN69 orthometric)",
            "grid": {"nx": n, "ny": n, "x_min": -half, "x_max": half, "y_min": -half, "y_max": half,
                     "note": "x = local East, y = local North relative to origin; rows are y from south to north"},
            "center_elevation_m": zs[(n * n) // 2],
            "z": grid,
        })
        print("RGE ALTI grid saved; center elevation", zs[(n * n) // 2])
    meta["layers"]["rge_alti"] = {
        "layer_id": "rge_alti",
        "provider": "IGN — Géoplateforme altimetry API",
        "dataset": "RGE ALTI® (ign_rge_alti_wld)",
        "license": "Licence Ouverte 2.0 (Etalab)",
        "attribution": "IGN — RGE ALTI®",
        "dataset_page": "https://geoservices.ign.fr/rgealti",
        "api_base": ALTI_URL,
        "download_url": ALTI_URL,
        "request": "resource=ign_rge_alti_wld, zonly=true, 31×31 grid over local [-165,165] m",
        "source_crs": "EPSG:4326 lon/lat input; output orthometric metres NGF-IGN69",
        "retrieved_at": now_iso(),
        "file": str(alti_path.relative_to(RAW.parents[1])).replace("\\", "/"),
        "size_bytes": alti_path.stat().st_size,
        "sha256": sha256_file(alti_path),
        "limitations": ["Z accuracy depends on source mix (LiDAR / correlation); check acc field not returned with zonly=true."]
    }
    meta["fetched_at"] = now_iso()
    meta["environment"] = {"python": sys.version.split()[0], "note": "run with D:/LyonCityTools/venv/Scripts/python.exe (pyproj 3.7.1)"}
    dump_json(meta_path, meta, indent=1)
    log_line("fetch.log", f"fetch complete: grdf rows={nlines}, bdtopo bbox={bb}")
    print("metadata written to", meta_path)


if __name__ == "__main__":
    main()
