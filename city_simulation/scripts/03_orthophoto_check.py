"""Step 03 — independent base-map registration check using IGN orthophotos.

Downloads WMTS tiles of ORTHOIMAGERY.ORTHOPHOTOS (IGN Géoplateforme, Licence
Ouverte 2.0) around the study block, resamples them into the local Lambert-93
metric frame, then overlays BD TOPO footprints and GRDF pipes for visual
registration verification. Output: reports/orthophoto_registration.png
"""
from __future__ import annotations

import io
import math
import sys
from pathlib import Path

import numpy as np
import requests
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import CONFIGS, LOGS, RAW, REPORTS, USER_AGENT, dump_json, load_json, log_line, now_iso, sha256_file

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MP
from pyproj import Transformer

WMTS = "https://data.geopf.fr/wmts"
LAYER = "ORTHOIMAGERY.ORTHOPHOTOS"
Z = 19
TILE = 256
CFG = load_json(CONFIGS / "origin.json")
OX, OY = CFG["origin"]["E_m"], CFG["origin"]["N_m"]
HALF = 150.0
L2W = Transformer.from_crs("EPSG:2154", "EPSG:4326", always_xy=True)


def lonlat_to_tile(lon, lat, z):
    n = 2 ** z
    x = (lon + 180.0) / 360.0 * n
    y = (1.0 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2.0 * n
    return x, y


def tile_xy_to_lonlat(tx, ty, z):
    n = 2 ** z
    lon = tx / n * 360.0 - 180.0
    lat = math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * ty / n))))
    return lon, lat


def main():
    sess = requests.Session()
    sess.headers.update({"User-Agent": USER_AGENT})
    cache = RAW / "orthophoto"
    cache.mkdir(parents=True, exist_ok=True)
    meta_path = RAW.parent / "metadata" / "sources.json"
    meta = load_json(meta_path, {"layers": {}})

    # bounding box of local [-160,160]^2 in WGS84
    cs = [L2W.transform(OX + x, OY + y) for x in (-162, 162) for y in (-162, 162)]
    lons = [c[0] for c in cs]; lats = [c[1] for c in cs]
    tx0, ty1 = lonlat_to_tile(min(lons), min(lats), Z)
    tx1, ty0 = lonlat_to_tile(max(lons), max(lats), Z)
    ix0, ix1 = int(math.floor(tx0)), int(math.floor(tx1))
    iy0, iy1 = int(math.floor(ty0)), int(math.floor(ty1))
    nx, ny = ix1 - ix0 + 1, iy1 - iy0 + 1
    mosaic = Image.new("RGB", (nx * TILE, ny * TILE))
    tiles = 0
    for iy in range(iy0, iy1 + 1):
        for ix in range(ix0, ix1 + 1):
            fp = cache / f"{Z}_{ix}_{iy}.jpg"
            if not fp.is_file():
                params = {"SERVICE": "WMTS", "REQUEST": "GetTile", "VERSION": "1.0.0", "LAYER": LAYER, "STYLE": "normal",
                          "TILEMATRIXSET": "PM", "FORMAT": "image/jpeg", "TILEMATRIX": str(Z), "TILEROW": str(iy), "TILECOL": str(ix)}
                r = sess.get(WMTS, params=params, timeout=60)
                if r.status_code != 200 or not r.headers.get("content-type", "").startswith("image"):
                    print("tile failed", ix, iy, r.status_code, r.headers.get("content-type"))
                    continue
                fp.write_bytes(r.content)
            im = Image.open(fp).convert("RGB")
            mosaic.paste(im, ((ix - ix0) * TILE, (iy - iy0) * TILE))
            tiles += 1
    print(f"tiles: {tiles} ({nx}x{ny}) z={Z}")
    meta["layers"]["orthophoto_basemap_check"] = {
        "layer_id": "orthophoto_basemap_check", "provider": "IGN — Géoplateforme WMTS", "dataset": "BD ORTHO® / ORTHOIMAGERY.ORTHOPHOTOS",
        "license": "Licence Ouverte 2.0 (Etalab)", "attribution": "IGN — BD ORTHO®",
        "api_base": WMTS, "download_url": WMTS, "wmts": {"LAYER": LAYER, "TILEMATRIXSET": "PM", "zoom": Z, "tile_rows": [iy0, iy1], "tile_cols": [ix0, ix1], "tiles_downloaded": tiles},
        "source_crs": "EPSG:3857 Web Mercator tiles (true-north up)", "retrieved_at": now_iso(),
        "folder": "data/raw/orthophoto", "purpose": "independent base-map visual registration check (not used for geometry)",
    }
    dump_json(meta_path, meta, indent=1)

    # resample into local ENU metric grid (0.25 m / px)
    res = 0.25
    span = 316.0
    npx = int(round(span / res))
    xs = np.linspace(-span / 2, span / 2, npx)
    ys = np.linspace(span / 2, -span / 2, npx)  # top row = north
    arr = np.zeros((npx, npx, 3), dtype=np.uint8)
    mos = np.asarray(mosaic)
    for j, y in enumerate(ys):
        lons_r, lats_r = L2W.transform(np.full(npx, OX) + xs, np.full(npx, OY + y))
        lons_r = np.asarray(lons_r); lats_r = np.asarray(lats_r)
        px = ((lons_r + 180) / 360 * (2 ** Z) - ix0) * TILE
        py = ((1 - np.arcsinh(np.tan(np.radians(lats_r))) / np.pi) / 2 * (2 ** Z) - iy0) * TILE
        pxi = np.clip(np.round(px).astype(int), 0, mos.shape[1] - 1)
        pyi = np.clip(np.round(py).astype(int), 0, mos.shape[0] - 1)
        arr[j] = mos[pyi, pxi]
    Image.fromarray(arr).save(REPORTS / "orthophoto_local.png")
    print("resampled orthophoto saved:", arr.shape)

    city = load_json(RAW.parent / "processed" / "city_local.json")
    extent = [xs[0], xs[-1], ys[-1], ys[0]]  # left,right,bottom,top
    fig, ax = plt.subplots(figsize=(14, 14), dpi=110)
    ax.imshow(arr, extent=extent, interpolation="bilinear")
    for r in city["roads"]:
        cx, cy = zip(*r["coords"]); ax.plot(cx, cy, color="#00e5ff", lw=0.9, alpha=0.55)
    for s in city["grdf_reference"]:
        cx, cy = zip(*s["coords"]); ax.plot(cx, cy, color="#ffcc00", lw=2.2, alpha=0.95)
    for b in city["buildings"]:
        col = "#ff2d55" if b["is_residential"] else ("#2f7bff" if b["usage"] == "Commercial et services" else "#ffffff")
        ring = b["ring"] + [b["ring"][0]]
        cx, cy = zip(*ring)
        ax.plot(cx, cy, color=col, lw=1.7, alpha=0.95)
        if b["area_m2"] > 80:
            ax.text(b["centroid"][0], b["centroid"][1], f"{b['height_m']:.0f}m", color="yellow", fontsize=7, ha="center", va="center", fontweight="bold")
    ax.add_patch(MP([(-HALF, -HALF), (HALF, -HALF), (HALF, HALF), (-HALF, HALF)], closed=True, fc="none", ec="white", lw=1.6, ls="--"))
    ax.set_xlim(-span / 2, span / 2); ax.set_ylim(-span / 2, span / 2); ax.set_aspect("equal")
    ax.set_xlabel("local East x (m)"); ax.set_ylabel("local North y (m)")
    ax.set_title("Registration check: IGN BD ORTHO (z19) resampled to L93 local frame\nred=BD TOPO Résidentiel footprint, blue=Commercial, white=other; yellow=GRDF public pipes; cyan=BD TOPO roads; heights from BD TOPO", fontsize=10)
    fig.savefig(REPORTS / "orthophoto_registration.png", bbox_inches="tight")
    plt.close(fig)
    log_line("orthophoto.log", f"orthophoto check done: tiles={tiles}, res={res} m/px")
    print("saved reports/orthophoto_registration.png")


if __name__ == "__main__":
    main()
