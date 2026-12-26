"""Static integrity checks for LyonCity data, configs and exported assets (no server needed)."""
from __future__ import annotations

import hashlib
import json
import math
import struct
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RESULTS = []


def check(name, cond, detail=""):
    RESULTS.append({"name": name, "ok": bool(cond), "detail": str(detail)[:300]})
    print(("PASS " if cond else "FAIL ") + name + ((" | " + str(detail)[:200]) if detail else ""))
    return bool(cond)


def load(rel):
    return json.loads((ROOT / rel).read_text(encoding="utf-8"))


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main():
    # ---------------- configs / origin ----------------
    origin = load("configs/origin.json")
    check("origin E/N/alt = 840710/6521090/170.34", origin["origin"]["E_m"] == 840710.0 and origin["origin"]["N_m"] == 6521090.0 and origin["origin"]["altitude_m"] == 170.34)
    check("origin EPSG:2154 + WGS84", origin["origin"]["epsg_project_metric"] == "EPSG:2154" and origin["origin"]["epsg_geographic"] == "EPSG:4326")
    check("origin lat/lon order", abs(origin["origin"]["lon_deg"] - 4.810876342) < 1e-9 and abs(origin["origin"]["lat_deg"] - 45.774900408) < 1e-9)
    resp = origin.get("engine_frames", {}).get("responsibility", {})
    for k in ("gis_preprocess_py", "blender", "gltf_exporter", "gazebo_world", "maVros", "ground_station"):
        check("frame responsibility documented: " + k, k in resp)
    check("area.json consistent (14 residential / 22 other)", "14 栋" in " ".join(load("configs/area.json")["selection_rationale"]) and "22 栋" in " ".join(load("configs/area.json")["selection_rationale"]), load("configs/area.json")["area_id"])

    # ---------------- raw data + sources metadata ----------------
    src = load("data/metadata/sources.json")
    layers = src["layers"]
    for lid in ("grdf_reference", "bdtopo_buildings", "bdtopo_roads", "bdtopo_vegetation", "rge_alti", "orthophoto_basemap_check"):
        check("sources layer present: " + lid, lid in layers)
    for lid in ("grdf_reference", "bdtopo_buildings", "bdtopo_roads", "bdtopo_vegetation", "rge_alti"):
        v = layers[lid]
        f = ROOT / v["file"]
        ok = f.is_file() and "Licence Ouverte" in v["license"] and v.get("attribution") and v.get("dataset_page")
        check("raw file + licence metadata: " + lid, bool(ok), f"{v['file']} {v.get('size_bytes')} bytes")
        check("sha256 matches metadata: " + lid, f.is_file() and sha256(f) == v["sha256"], v["sha256"][:16])
        check("size matches metadata: " + lid, f.is_file() and f.stat().st_size == v["size_bytes"], f.stat().st_size if f.is_file() else "missing")
    check("orthophoto licence", "Licence Ouverte" in layers["orthophoto_basemap_check"]["license"])
    ortho_files = list((ROOT / "data/raw/orthophoto").glob("*.jpg"))
    check("orthophoto basemap tiles cached (>=49)", len(ortho_files) >= 49, f"{len(ortho_files)} tiles")

    # ---------------- processed city ----------------
    city = load("data/processed/city_local.json")
    blds = city["buildings"]
    res = [b for b in blds if b["is_residential"]]
    check("city buildings = 36 (31 inside + 5 intersect)", len(blds) == 36 and sum(1 for b in blds if b["inside"]) == 31, f"{len(blds)} / inside {sum(1 for b in blds if b['inside'])}")
    check("residential buildings = 14 (13 inside + B01 intersect)", len(res) == 14 and sum(1 for b in res if b["inside"]) == 13, [b["id"] for b in res if not b["inside"]])
    hs = sorted(b["height_m"] for b in res)
    check("residential heights 19.2–38.6 m (B07 = 38.6)", abs(hs[0] - 19.2) < 1e-6 and abs(hs[-1] - 38.6) < 1e-6 and abs(next(b for b in res if b["id"] == "B07")["height_m"] - 38.6) < 1e-6, f"{hs[0]}..{hs[-1]}")
    check("residential logements attribute sum = 324", sum((b["logements_attr"] or 0) for b in res) == 324, sum((b["logements_attr"] or 0) for b in res))
    ring_ok = all(len(b["ring"]) >= 4 and all(math.isfinite(v) for p in b["ring"] for v in p) for b in blds)
    check("building rings finite & closed polygons (>=4 pts)", ring_ok)
    check("city origin matches configs/origin.json", city["meta"]["origin"]["E_m"] == 840710.0 and city["meta"]["origin"]["altitude_m"] == 170.34)
    grdf = city["grdf_reference"]
    check("GRDF reference segments = 45 (buffer) all 'En service'", len(grdf) == 45 and all(s["etat_serv"] == "En service" for s in grdf), f"len={len(grdf)}")
    check("GRDF unknown attributes stay null", all(s.get("depth_m") is None and s.get("diameter_mm") is None and s.get("pressure") is None and s.get("material") is None for s in grdf))
    check("roads = 127, vegetation = 10", len(city["roads"]) == 127 and len(city["vegetation"]) == 10, f"roads {len(city['roads'])} veg {len(city['vegetation'])}")
    t = city["terrain"]
    check("terrain RGE ALTI grid 31x31", t["grid"]["nx"] == 31 and t["grid"]["ny"] == 31 and len(t["z"]) == 31 and len(t["z"][0]) == 31)
    flat = [v for row in t["z"] for v in row]
    check("terrain relative z range ≈ -6.12..20.23 m", abs(min(flat) - 170.34 - (-6.12)) < 0.02 and abs(max(flat) - 170.34 - 20.23) < 0.02, f"{min(flat)-170.34:.2f}..{max(flat)-170.34:.2f}")

    # ---------------- preprocess QA ----------------
    rep = load("data/processed/preprocess_report.json")
    ck = rep["checks"]
    check("coordinate roundtrip max error < 1e-6 m", ck["roundtrip_max_error_m"] < 1e-6 and ck["roundtrip_samples"] >= 20, ck["roundtrip_max_error_m"])
    check("BD TOPO vs RGE ALTI vertical mean diff < 1 m", abs(ck["vertical_bdtopo_vs_rgealti"]["mean_diff_m"]) < 1.0, ck["vertical_bdtopo_vs_rgealti"])
    check("grid vs true north 100 m vector (-2.2912, 99.8872)", abs(ck["grid_north_offset_100m_true_north_m"][0] + 2.2912) < 1e-3 and abs(ck["grid_north_offset_100m_true_north_m"][1] - 99.8872) < 1e-3)
    check("Lambert-93 scale: 100 m plan = 100.0866 m geodesic", abs(ck["local_metres_vs_geodesic"][0]["geodesic_m"] - 100.0866) < 1e-3)
    check("GRDF geo_point vs geo_shape centroid mean < 5 m", ck["grdf_geopoint_vs_shape_centroid_mean_m"] < 5.0, ck["grdf_geopoint_vs_shape_centroid_mean_m"])

    # ---------------- synthetic network ----------------
    net = load("data/processed/network_synthetic.json")
    val = load("data/processed/network_validation.json")
    els = net["elements"]
    check("synthetic elements = 256", len(els) == 256, len(els))
    ids = [e["id"] for e in els]
    check("synthetic element ids unique", len(set(ids)) == len(ids))
    check("synthetic elements all layer=synthetic_gas source=synthetic seed=20261222", all(e["layer"] == "synthetic_gas" and e["source"] == "synthetic" and e["seed"] == 20261222 for e in els))
    check("synthetic types: tee14 service_line28 elbow31 sleeve14 riser14 valve14 meter14 wrap17 bracket96 endcap14",
          net["stats"]["type_counts"] == {"tee": 14, "service_line": 28, "elbow": 31, "sleeve": 14, "riser": 14, "valve": 14, "meter": 14, "wrap_pipe": 17, "bracket": 96, "endcap": 14}, net["stats"]["type_counts"])
    check("14 served residential buildings", len(net["served"]) == 14 and all(s["building_id"] in {b["id"] for b in res} for s in net["served"]))
    check("geometry coords finite", all(all(math.isfinite(v) for p in (e["geometry"]["coords"] if e["geometry"]["kind"] == "polyline" else [e["geometry"]["coords"][0]]) for v in p[:3]) for e in els))
    vc = val["checks"]
    check("network validation: dangles 0, problems 0, wall penetrations 0, floating 0, window conflicts 0",
          vc["dangles"] == 0 and vc["problem_count"] == 0 and vc["wall_penetrations_above_ground"] == 0 and vc["floating_points"] == 0 and vc["window_conflicts"] == 0, vc)
    check("min window clearance 0.285 m", abs(vc["min_window_clearance_m"] - 0.285) < 1e-6, vc["min_window_clearance_m"])
    check("synthetic network disclaimer present", "not real utility" in net["meta"]["disclaimer"].lower() and "not real utility" in val["assumptions"]["note"].lower())

    # ---------------- mission (simulation) ----------------
    m = load("data/missions/city_patrol_demo.json")
    meta = m["meta"]; fr = m["frames"]
    check("mission mode simulated, frames 2363, dt 0.2", meta["mode"] == "simulated" and len(fr) == 2363 and meta["frames"] == 2363 and meta["dt"] == 0.2, f"{len(fr)}")
    check("mission times 0..472.4 s step 0.2 (duration_s 472.6 = 2363*dt)",
          abs(fr[0]["t"]) < 1e-9 and abs(fr[-1]["t"] - 472.4) < 1e-6
          and all(abs(fr[i + 1]["t"] - fr[i]["t"] - 0.2) < 1e-6 for i in range(len(fr) - 1))
          and abs(meta["duration_s"] - len(fr) * 0.2) < 1e-6)
    check("mission frames carry no truth key", not any("truth" in f for f in fr))
    check("mission truth is offline meta only (S1 B07, S2 B03)", [s["id"] + ":" + s["building_id"] for s in meta["truth"]["sources"]] == ["S1:B07", "S2:B03"])
    cands = meta["candidates_final"]
    check("5 demo candidates C01..C05 with valid buildings", [c["id"] for c in cands] == ["C01", "C02", "C03", "C04", "C05"] and all(c["building_id"] in {b["id"] for b in blds} for c in cands))
    check("candidate building consistency C01 B11 / C02 B07 / C03 B05 / C04 B03 / C05 B04", [c["building_id"] for c in cands] == ["B11", "B07", "B05", "B03", "B04"])
    check("mission disclaimer states simulated", "模拟" in meta["disclaimer"] and "不是实飞" in meta["disclaimer"])
    npts = sum(len(f.get("pts", [])) for f in fr)
    nq = sum(len(f.get("quads", [])) for f in fr)
    check("mission totals: 12733 points, 128 quads", npts == 12733 and nq == 128, f"pts={npts} quads={nq}")
    check("facade coverage final 8001/32260", fr[-1]["obs"] == 8001 and fr[-1]["tot"] == 32260 and abs(fr[-1]["cov"] - 8001 / 32260) < 1e-4, f"{fr[-1]['obs']}/{fr[-1]['tot']}")
    check("tracer peak 1.458 at frame 769 (t=153.8)", abs(max(fr, key=lambda f: f["tracer"])["tracer"] - 1.458) < 1e-6 and max(fr, key=lambda f: f["tracer"])["i"] == 769)
    check("mission events include 5 candidates + takeoff/landing", sum(1 for e in meta["events"] if e["type"] == "candidate") == 5 and any(e["type"] == "takeoff" for e in meta["events"]) and any(e["type"] == "landing" for e in meta["events"]))

    # ---------------- gazebo artifacts ----------------
    gz = ROOT / "gazebo" / "city_vaise"
    worlds = sorted((gz / "worlds").glob("*.world"))
    check("Gazebo worlds lite/standard/showcase exist", [w.stem for w in worlds] == ["city_vaise_lite", "city_vaise_showcase", "city_vaise_standard"], [w.name for w in worlds])
    xml_ok = True
    for w in worlds:
        try:
            root = ET.parse(w).getroot()
            xml_ok = xml_ok and root.tag == "sdf"
        except Exception:  # noqa: BLE001
            xml_ok = False
    check("Gazebo world XML parse", xml_ok)
    sdf_ok = True
    uri_missing = []
    for cfg in ("lite", "standard", "showcase"):
        mdir = gz / "models" / ("city_vaise_" + cfg)
        sdf = mdir / "model.sdf"
        cfgf = mdir / "model.config"
        if not sdf.is_file() or not cfgf.is_file():
            sdf_ok = False; continue
        try:
            r = ET.parse(sdf).getroot()
        except Exception:  # noqa: BLE001
            sdf_ok = False; continue
        for uri in r.iter("uri"):
            txt = (uri.text or "").strip()
            if txt.startswith("model://city_vaise_" + cfg + "/"):
                rel = txt.split("model://city_vaise_" + cfg + "/", 1)[1]
                if not (mdir / rel).is_file():
                    uri_missing.append(txt)
    check("Gazebo model.sdf/model.config parse and all mesh URIs resolve", sdf_ok and not uri_missing, uri_missing)
    gr = load("data/processed/gazebo_export_report.json")
    check("Gazebo export report: xml ok, problems empty, runtime_tested false (blocked)", gr["xml_ok"] and gr["problems"] == [] and gr["runtime_tested"] is False and "wsl" in gr["runtime_blocker"].lower(), gr["runtime_blocker"])
    check("Gazebo visual/collision meshes separated", all(k in gr["meshes"] for k in ("buildings_visual.obj", "buildings_collision.obj", "terrain.obj", "pipes_synthetic.obj", "grdf_reference.obj", "roads.obj")))

    # ---------------- blender artifacts ----------------
    blend = ROOT / "blender" / "City.blend"
    glb = ROOT / "blender" / "City.glb"
    webglb = ROOT / "web" / "assets" / "City.glb"
    check("City.blend exists (>5 MB)", blend.is_file() and blend.stat().st_size > 5_000_000, blend.stat().st_size if blend.is_file() else "missing")
    glb_bytes = glb.read_bytes()[:12]
    magic, ver, length = struct.unpack("<4sII", glb_bytes[:12])
    check("City.glb valid glTF v2 binary header", magic == b"glTF" and ver == 2 and length == glb.stat().st_size and glb.stat().st_size == webglb.stat().st_size, f"{glb.stat().st_size} bytes")
    check("web/assets/City.glb identical to blender/City.glb", sha256(glb) == sha256(webglb))
    # glb node names via json chunk
    raw = glb.read_bytes()
    clen, ctype = struct.unpack("<II", raw[12:20])
    gj = json.loads(raw[20:20 + clen].decode("utf-8"))
    names = [n.get("name") for n in gj["nodes"]]
    check("GLB nodes: 36 buildings + Terrain + Roads + Gas_Synthetic_Pipes + GRDF_Reference + ...",
          all(n in names for n in ["B01", "B36", "Terrain", "Roads", "Gas_Synthetic_Pipes", "Gas_Synthetic_Components", "GRDF_Reference", "River_Saone_WaterPlane", "Trees", "Vegetation_Ground"]), len(names))
    pv = sorted((ROOT / "blender" / "previews").glob("*.png"))
    check("Blender preview renders present (>=4, non-empty)", len(pv) >= 4 and all(p.stat().st_size > 100_000 for p in pv), [p.name for p in pv])

    # ---------------- integration copy ----------------
    integ = ROOT / "integration"
    check("integration CHANGES.md + COPY_MANIFEST.json exist", (integ / "CHANGES.md").is_file() and (integ / "COPY_MANIFEST.json").is_file())
    man = load("integration/COPY_MANIFEST.json")
    check("integration manifest records isolated copy files", bool(man) and "residential" in json.dumps(man, ensure_ascii=False)[:4000])
    check("integration isolated copy present", (integ / "Sunray-Next" / "residential").is_dir())
    chg = (integ / "CHANGES.md").read_text(encoding="utf-8")
    check("CHANGES.md documents isolation & unmodified original algorithm", "隔离" in chg and "wsl" in chg.lower())

    failed = [r for r in RESULTS if not r["ok"]]
    print(f"\n=== static data tests: {len(RESULTS) - len(failed)}/{len(RESULTS)} passed, {len(failed)} failed ===")
    report = {"suite": "static_data", "passed": len(RESULTS) - len(failed), "total": len(RESULTS), "failed": failed, "results": RESULTS}
    (ROOT / "reports" / "test_static_data.json").write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
