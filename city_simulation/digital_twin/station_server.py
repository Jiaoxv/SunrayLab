"""Lyon Vaise city digital-twin ground station — local FastAPI backend.

Local-only (127.0.0.1). Serves the Three.js/Vue front end, the city metadata,
mission recordings and a WebSocket stream that supports live pacing, replay,
`after=N` resume and automatic reconnect on the client side.

Run:
  D:/LyonCityTools/venv/Scripts/python.exe digital_twin/station_server.py --port 8830
"""
from __future__ import annotations

import argparse
import asyncio
import csv
import io
import json
import math
import time
import threading
from pathlib import Path
from typing import Optional

import uvicorn
from fastapi import FastAPI, HTTPException, Query, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, PlainTextResponse, Response
from fastapi.staticfiles import StaticFiles

try:  # websockets is a uvicorn dependency; client disconnects can surface as ConnectionClosed
    from websockets.exceptions import ConnectionClosed
except Exception:  # pragma: no cover
    ConnectionClosed = ConnectionError

ROOT = Path(__file__).resolve().parents[1]
WEB = ROOT / "web"
PROCESSED = ROOT / "data" / "processed"
MISSIONS = ROOT / "data" / "missions"
CONFIGS = ROOT / "configs"
DEFAULT_MISSION = "city_patrol_demo"
PT_COLORS = {0: (150, 150, 150), 1: (220, 225, 232), 2: (255, 180, 20), 3: (90, 220, 160)}


def load_json(path, default=None):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except Exception:
        return default


class Feed:
    """Publishes frames of a mission as a stream (thread-safe, monotonic revision)."""

    def __init__(self, mission):
        self.meta = mission["meta"]
        self.frames = mission["frames"]
        self.revision = 0
        self.done = False
        self.clients = 0

    @property
    def n(self):
        return len(self.frames)


class LiveRun:
    """Background pacing thread producing frames into a Feed (live mode)."""

    def __init__(self, mission, speed=1.0, live=True):
        self.mission = mission
        self.speed = max(0.05, float(speed))
        self.live = live
        self.feed = Feed(mission)
        self.feed.frames = []
        self.published = 0
        self.lock = threading.Lock()
        self.running = False
        self.started_at = None

    def start(self):
        if self.running:
            return
        self.running = True
        self.started_at = time.time()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        frames = self.mission["frames"]
        dt = self.mission["meta"]["dt"]
        try:
            for fr in frames:
                self.feed.frames.append(fr)
                with self.lock:
                    self.published += 1
                    self.feed.revision += 1
                if self.live:
                    delay = dt / self.speed
                    target = self.started_at + len(self.feed.frames) * delay
                    sleep = target - time.time()
                    if sleep > 0:
                        time.sleep(sleep)
                else:
                    # replay pacing at speed*5 fps
                    time.sleep(min(0.25, 0.05 / self.speed))
            time.sleep(0.4)
        finally:
            self.feed.done = True
            self.feed.revision += 1


class ReplayRun:
    """Streams a mission recording from memory (no thread needed; frames available at once)."""

    def __init__(self, mission):
        self.feed = Feed(mission)
        self.feed.done = True

    def start(self):
        pass


RUNS: dict[str, LiveRun] = {}
RUNS_LOCK = threading.Lock()
MISSIONS_CACHE: dict[str, dict] = {}


def get_mission(mid: str):
    if mid in MISSIONS_CACHE:
        return MISSIONS_CACHE[mid]
    p = MISSIONS / f"{mid}.json"
    if not p.is_file():
        return None
    m = load_json(p)
    MISSIONS_CACHE[mid] = m
    return m


def get_or_create_run(mode: str, mid: str, speed: float):
    key = f"{mode}:{mid}:{speed:.2f}"
    with RUNS_LOCK:
        if key not in RUNS or (mode == "live" and RUNS[key].feed.done):
            m = get_mission(mid)
            if m is None:
                return None
            if mode == "live":
                run = LiveRun(m, speed=speed, live=True)
                run.start()
            else:
                run = ReplayRun(m)
            RUNS[key] = run
        return RUNS[key]


def create_app() -> FastAPI:
    app = FastAPI(title="Lyon Vaise Digital Twin Ground Station", docs_url=None, redoc_url=None, openapi_url=None)
    cache = {"city": None, "net": None, "report": None}

    def city():
        if cache["city"] is None:
            cache["city"] = load_json(PROCESSED / "city_local.json")
        return cache["city"]

    def net():
        if cache["net"] is None:
            cache["net"] = load_json(PROCESSED / "network_synthetic.json")
        return cache["net"]

    @app.get("/api/health")
    def health():
        return {"ok": True, "time": time.time(), "missions": [p.stem for p in sorted(MISSIONS.glob("*.json"))]}

    @app.get("/api/city")
    def api_city():
        c = city(); n = net()
        buildings = []
        for b in c["buildings"]:
            buildings.append({k: b[k] for k in ("id", "cleabs", "usage", "usage2", "nature", "is_residential", "is_annex", "hauteur_attr_m", "etages_attr",
                                                "logements_attr", "date_apparition", "materiau_murs_code", "materiau_toit_code", "altitude_min_sol_m",
                                                "z_base_local", "z_top_local", "height_m", "height_source", "area_m2", "centroid", "bbox", "inside", "ring", "rnb")})
        stats = {
            "buildings": len(c["buildings"]), "residential": sum(1 for b in c["buildings"] if b["is_residential"]),
            "roads": len(c["roads"]), "grdf_segments": len(c["grdf_reference"]),
            "grdf_length_m": round(sum(s["length_m"] for s in c["grdf_reference"]), 1),
            "synthetic_elements": len(n["elements"]), "synthetic_served": len(n["served"]),
            "terrain": c["terrain"]["grid"],
        }
        return {"meta": c["meta"], "stats": stats, "buildings": buildings,
                "network": {"served": n["served"], "stats": n["stats"], "elements": n["elements"], "meta": n["meta"]},
                "grdf": c["grdf_reference"],
                "terrain": c["terrain"],
                "report": load_json(PROCESSED / "preprocess_report.json", {})}

    @app.get("/api/missions")
    def api_missions():
        out = []
        for p in sorted(MISSIONS.glob("*.json")):
            m = load_json(p)
            if not m:
                continue
            meta = dict(m["meta"])
            meta.pop("truth", None)
            out.append(meta)
        return out

    @app.get("/api/mission/{mid}")
    def api_mission(mid: str, truth: int = 0):
        m = get_mission(mid)
        if m is None:
            raise HTTPException(404, "mission not found")
        meta = json.loads(json.dumps(m["meta"]))
        if not truth:
            meta.pop("truth", None)
        return {"meta": meta, "frames": m["frames"]}

    @app.get("/api/truth/{mid}")
    def api_truth(mid: str):
        m = get_mission(mid)
        if m is None:
            raise HTTPException(404, "mission not found")
        return {"truth": m["meta"].get("truth", {}), "note": "仿真真值，仅离线真值层使用，默认关闭，不下发给任何控制或定位算法"}

    @app.websocket("/ws/stream")
    async def ws_stream(sock: WebSocket, mode: str = "replay", mission: str = DEFAULT_MISSION, speed: float = 8.0):
        if sock.headers.get("origin") not in (None, "http://" + sock.headers.get("host", "")):
            await sock.close(code=1008)
            return
        try:
            after = int(sock.query_params.get("after", "0"))
        except ValueError:
            await sock.close(code=1008)
            return
        if after < 0 or after > 200000:
            await sock.close(code=1008)
            return
        m = get_mission(mission)
        if m is None:
            await sock.close(code=1008)
            return
        speed = max(0.05, min(200.0, float(speed)))
        await sock.accept()
        run = get_or_create_run(mode, mission, speed)
        feed: Feed = run.feed
        idx = after
        last_rev = -1
        meta_public = dict(m["meta"])
        meta_public.pop("truth", None)
        meta_public.update({"type": "meta", "stream_mode": mode, "after": after, "speed": speed,
                            "pose_frame": "local ENU metres: x=East, y=North, z=Up (origin EPSG:2154 840710,6521090, alt 170.34 m NGF-IGN69)",
                            "note": "truth layer is never sent on the stream; fetch /api/truth/{id} only for the offline truth overlay"})
        t0 = time.monotonic()
        dt = float(m["meta"].get("dt", 0.2))
        try:
            while True:
                if feed.revision != last_rev:
                    await sock.send_json(meta_public)
                    last_rev = feed.revision
                while idx < len(feed.frames):
                    if mode == "replay":
                        due = t0 + (idx - after) * dt / speed
                        if time.monotonic() < due:
                            break
                    await sock.send_json({"type": "frame", **feed.frames[idx]})
                    idx += 1
                if feed.done and idx >= len(feed.frames):
                    break
                await asyncio.sleep(0.02 if mode == "replay" else 0.06)
            await sock.send_json({"type": "end", "frames": len(feed.frames), "sent": idx, "done": True})
            await sock.close()
        except (WebSocketDisconnect, ConnectionClosed, RuntimeError, ConnectionError, OSError):
            return

    # ---------- exports (computed from a recorded mission; frame = inclusive upper index) ----------
    def frames_upto(mid, frame):
        m = get_mission(mid)
        if m is None:
            raise HTTPException(404, "mission not found")
        fr = m["frames"]
        if frame is None:
            frame = len(fr) - 1
        frame = max(0, min(len(fr) - 1, frame))
        return m, fr[:frame + 1], frame

    @app.get("/api/export/ply")
    def export_ply(mid: str = DEFAULT_MISSION, frame: Optional[int] = None, kind: str = "all"):
        m, frs, fi = frames_upto(mid, frame)
        pts = []
        seen = set()
        for f in frs:
            for p in f.get("pts", []):
                t = int(p[3]) if len(p) > 3 else 1
                if kind == "lidar" and t not in (0, 1):
                    continue
                if kind == "pipes" and t != 2:
                    continue
                k = (round(p[0], 2), round(p[1], 2), round(p[2], 2), t)
                if k in seen:
                    continue
                seen.add(k)
                pts.append((p[0], p[1], p[2], t))
        traj = [(f["p"][0], f["p"][1], f["p"][2], 3) for f in frs]
        allp = pts + traj
        buf = io.StringIO()
        buf.write("ply\nformat ascii 1.0\ncomment Lyon Vaise digital twin export (local ENU metres, origin L93 840710,6521090 alt 170.34)\n")
        buf.write("comment fields: x y z type(0 ground,1 facade,2 synthetic pipe hit,3 trajectory) source: simulated mission, not a real flight\n")
        buf.write(f"element vertex {len(allp)}\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n")
        for x, y, z, t in allp:
            r, g, b = PT_COLORS.get(t, (255, 255, 255))
            buf.write(f"{x:.3f} {y:.3f} {z:.3f} {r} {g} {b}\n")
        return Response(buf.getvalue(), media_type="text/plain", headers={"Content-Disposition": f'attachment; filename="city_cloud_{mid}_{fi}.ply"'})

    @app.get("/api/export/geojson")
    def export_geojson(frame: Optional[int] = None, layer: str = "all"):
        c = city(); n = net()
        feats = []
        o = c["meta"]["origin"]
        prop_meta = {"origin_EPSG2154_E": o["E_m"], "origin_EPSG2154_N": o["N_m"], "origin_alt_NGF69": o["altitude_m"],
                     "coordinate_note": "coordinates are local ENU metres relative to origin; add origin E/N to obtain EPSG:2154; CRS of source layers: BD TOPO EPSG:4326/NGF-IGN69, GRDF EPSG:4326"}
        if layer in ("all", "synthetic"):
            for el in n["elements"]:
                g = el["geometry"]
                if g["kind"] == "polyline":
                    geom = {"type": "LineString", "coordinates": [[p[0], p[1], p[2]] for p in g["coords"]]}
                else:
                    geom = {"type": "Point", "coordinates": g["coords"][0]}
                feats.append({"type": "Feature", "geometry": geom, "properties": {"layer": "synthetic_gas", "id": el["id"], "type": el["type"], "building_id": el["building_id"], "source": "synthetic", "depth_m": el.get("depth_m"), "material": el.get("material")}})
        if layer in ("all", "grdf"):
            for s in c["grdf_reference"]:
                feats.append({"type": "Feature", "geometry": {"type": "LineString", "coordinates": [[p[0], p[1]] for p in s["coords"]]},
                              "properties": {"layer": "grdf_reference", "id": s["id"], "etat_serv": s["etat_serv"], "depth_m": None, "diameter_mm": None, "pressure": None, "material": None, "source": "GRDF public reference"}})
        if layer in ("all", "buildings"):
            for b in c["buildings"]:
                ring = b["ring"] + [b["ring"][0]]
                feats.append({"type": "Feature", "geometry": {"type": "Polygon", "coordinates": [[[p[0], p[1], b["z_top_local"]] for p in ring]]},
                              "properties": {"layer": "buildings", "id": b["id"], "usage": b["usage"], "height_m": b["height_m"], "source": "BD TOPO V3 batiment (IGN)"}})
        if layer in ("all", "survey"):
            m, frs, fi = frames_upto(DEFAULT_MISSION, frame)
            for f in frs:
                for q in f.get("quads", []):
                    feats.append({"type": "Feature", "geometry": {"type": "Point", "coordinates": q}, "properties": {"layer": "survey_surface_patch", "building_id": q[0], "edge": q[1], "u0": q[2], "u1": q[3], "z0": q[4], "z1": q[5], "source": "simulated ray-cast reconstruction"}})
        return JSONResponse({"type": "FeatureCollection", "properties": prop_meta, "features": feats})

    @app.get("/api/export/csv")
    def export_csv(mid: str = DEFAULT_MISSION, frame: Optional[int] = None):
        m, frs, fi = frames_upto(mid, frame)
        buf = io.StringIO()
        w = csv.writer(buf)
        w.writerow(["t_s", "x_m", "y_m", "z_m", "yaw_deg", "vx_mps", "vy_mps", "agl_m", "tracer", "coverage_ratio", "observed_bins", "total_bins", "new_hits"])
        for f in frs:
            w.writerow([f["t"], f["p"][0], f["p"][1], f["p"][2], f["yaw"], f["v"][0], f["v"][1], f["agl"], f["tracer"], f["cov"], f["obs"], f["tot"], f["hits"]])
        return Response(buf.getvalue(), media_type="text/csv", headers={"Content-Disposition": f'attachment; filename="telemetry_{mid}_{fi}.csv"'})

    @app.get("/api/export/nav")
    def export_nav(mid: str = DEFAULT_MISSION):
        m = get_mission(mid)
        if m is None:
            raise HTTPException(404)
        buf = io.StringIO()
        w = csv.writer(buf)
        w.writerow(["name", "type", "lat", "lon", "alt_m_ngf69", "x_local_m", "y_local_m", "z_local_m"])
        t2w = _transformer()
        for f in m["frames"][::5]:
            lon, lat = t2w.transform(m["meta"]["origin"]["E_m"] + f["p"][0], m["meta"]["origin"]["N_m"] + f["p"][1])
            w.writerow([f"t{f['t']:.1f}", "trajectory", f"{lat:.7f}", f"{lon:.7f}", round(m["meta"]["origin"]["altitude_m"] + f["p"][2], 2), f["p"][0], f["p"][1], f["p"][2]])
        return Response(buf.getvalue(), media_type="text/csv", headers={"Content-Disposition": f'attachment; filename="trajectory_wgs84_{mid}.csv"'})

    @app.get("/api/config/origin")
    def api_origin():
        return load_json(CONFIGS / "origin.json", {})

    # static front end
    app.mount("/static", StaticFiles(directory=str(WEB)), name="static")
    app.mount("/assets", StaticFiles(directory=str(WEB / "assets")), name="assets")

    @app.get("/")
    def index():
        return FileResponse(WEB / "index.html")

    return app


def _transformer():
    from pyproj import Transformer
    return Transformer.from_crs("EPSG:2154", "EPSG:4326", always_xy=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8830)
    ap.add_argument("--host", default="127.0.0.1")
    args = ap.parse_args()
    app = create_app()
    print(f"Lyon Vaise ground station: http://{args.host}:{args.port}/")
    uvicorn.run(app, host=args.host, port=args.port, log_level="info")


if __name__ == "__main__":
    main()
