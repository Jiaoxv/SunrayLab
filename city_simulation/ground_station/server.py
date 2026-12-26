"""LyonCity_V2 unified ground station (FastAPI).

    D:/LyonCityTools/venv/Scripts/python.exe ground_station/server.py --port 8830

Serves the new UI at ``/``, the previous LyonCity UI at ``/legacy/`` and keeps
every legacy REST / WebSocket route of ``digital_twin/station_server.py``.
"""
from __future__ import annotations

import argparse
import asyncio
import csv
import io
import json
import logging
import math
import os
import struct
import subprocess
import sys
import time
from pathlib import Path
from typing import Optional

import numpy as np
import uvicorn
from fastapi import FastAPI, HTTPException, Query, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "digital_twin"))
import station_server as legacy  # noqa: E402  (unchanged legacy module)

from ground_station.protocol import PROTOCOL_VERSION, DATA_TYPES, MISSION_STATES, decode_frame, encode_frame  # noqa: E402
from ground_station.hub import Hub, PT_COLORS  # noqa: E402
from ground_station.store import Store  # noqa: E402
from ground_station.reconstruction import ReconstructConfig, Reconstructor, TSDFVolume, occupancy_mesh, write_ply, write_pcd, write_glb, write_obj  # noqa: E402
from ground_station import report  # noqa: E402

WEB_V2 = ROOT / "web_v2"
DATA_V2 = ROOT / "data" / "v2"
FRAMES_CONFIG = ROOT / "configs" / "v2_frames.json"
try:
    from websockets.exceptions import ConnectionClosed
except Exception:  # pragma: no cover
    ConnectionClosed = ConnectionError


def load_json(p, default=None):
    try:
        return json.loads(Path(p).read_text(encoding="utf-8"))
    except Exception:
        return default


# --------------------------------------------------------------------------- app
def create_app(db_path: Optional[Path] = None, recon_cfg: Optional[ReconstructConfig] = None) -> FastAPI:
    app = FastAPI(title="LyonCity_V2 Ground Station", docs_url=None, redoc_url=None, openapi_url=None)
    app.state.started = time.time()
    app.state.mode = "inspection"           # inspection | evaluation
    app.state.store = Store(db_path or DATA_V2 / "missions.sqlite3", legacy_missions_dir=ROOT / "data" / "missions")
    app.state.hub = Hub(app.state.store, recon_cfg)
    app.state.meshes: dict[str, dict] = {}  # mission_id -> latest mesh result (arrays kept in memory)
    app.state.frames_cfg = load_json(FRAMES_CONFIG, {"frames": {}})
    app.state.reports: dict[str, dict] = {}
    hub: Hub = app.state.hub
    store: Store = app.state.store

    def need_mission(mid: str):
        ms = hub.get(mid)
        if ms is None and legacy.get_mission(mid) is not None:
            ms = hub.get(mid, create_source="simulated", provider="lyoncity_file")
        if ms is None:
            raise HTTPException(404, "mission not found")
        return ms

    def same_origin(sock: WebSocket) -> bool:
        return sock.headers.get("origin") in (None, "http://" + sock.headers.get("host", ""))

    # ------------------------------------------------------------ system / mode
    @app.get("/api/v1/health")
    def v1_health():
        return dict(ok=True, protocol_version=PROTOCOL_VERSION, time=time.time(), uptime_s=round(time.time() - app.state.started, 1),
                    mode=app.state.mode, data_types=sorted(DATA_TYPES), mission_states=MISSION_STATES,
                    missions=[m["id"] for m in hub.list_missions()], version="LyonCity_V2 2.0")

    @app.get("/api/v1/mode")
    def get_mode():
        return dict(mode=app.state.mode, note="evaluation 模式才允许读取仿真真值层；正常巡检模式不会返回真值")

    @app.post("/api/v1/mode")
    def set_mode(body: dict):
        mode = body.get("mode")
        if mode not in ("inspection", "evaluation"):
            raise HTTPException(400, "mode must be inspection or evaluation")
        app.state.mode = mode
        return dict(mode=mode)

    @app.get("/api/v1/config/frames")
    def frames():
        return app.state.frames_cfg

    # ---------------------------------------------------------------- missions
    @app.get("/api/v1/missions")
    def missions():
        return [m for m in hub.list_missions()]

    @app.post("/api/v1/missions")
    def create_mission(body: dict):
        mid = (body.get("id") or f"mission_{int(time.time())}").strip()
        if not mid.replace("_", "").replace("-", "").isalnum():
            raise HTTPException(400, "mission id must be alphanumeric")
        if store.get_mission(mid):
            raise HTTPException(409, "mission exists")
        store.upsert_mission(mid, name=body.get("name") or mid, source=body.get("source", "simulated"), provider="store", status="pending",
                             state="pending", vehicle_id=body.get("vehicle_id", "SUNRAY-150"), frame_id=body.get("frame_id", "map"),
                             meta={"note": body.get("note", ""), "created_by": "api"})
        return store.get_mission(mid)

    @app.get("/api/v1/missions/{mid}")
    def mission(mid: str):
        row = store.get_mission(mid)
        if row is None:
            ms = hub.get(mid)
            if ms is None:
                raise HTTPException(404, "mission not found")
            row = hub.list_missions()[0]
        row = dict(row)
        row["truth"] = None
        ms = hub.get(mid)
        if ms:
            row["live"] = ms.meta()
            row["live"]["recon"] = ms.recon.meta()
        return row

    @app.post("/api/v1/missions/{mid}/finish")
    def finish(mid: str, body: Optional[dict] = None):
        ms = need_mission(mid)
        hub.finish(ms, (body or {}).get("success"))
        return hub.integrity(ms)

    @app.get("/api/v1/missions/{mid}/integrity")
    def integrity(mid: str):
        return hub.integrity(need_mission(mid))

    @app.post("/api/v1/missions/{mid}/state")
    def set_state(mid: str, body: dict):
        ms = need_mission(mid)
        st = body.get("state")
        if st not in MISSION_STATES:
            raise HTTPException(400, f"state must be one of {MISSION_STATES}")
        with ms.lock:
            ms.state = st
            ms.revision += 1
        store.upsert_mission(mid, state=st, status="finished" if st in ("finished", "aborted") else "recording")
        return dict(state=st)

    @app.delete("/api/v1/missions/{mid}")
    def delete_mission(mid: str, confirm: int = 0):
        row = store.get_mission(mid)
        if row is None:
            raise HTTPException(404, "mission not found")
        if not confirm:
            raise HTTPException(400, "pass ?confirm=1 to delete a mission and all its frames")
        if row.get("provider") == "lyoncity_file" or mid == "sunray_next_multi2":
            raise HTTPException(403, "imported history cannot be deleted from the ground station")
        store.delete_mission(mid)
        hub.missions.pop(mid, None)
        app.state.meshes.pop(mid, None)
        return dict(deleted=mid)

    @app.get("/api/v1/missions/{mid}/telemetry")
    def telemetry(mid: str, after_t: float = -1.0, limit: int = 5000):
        need_mission(mid)
        rows = store.telemetry(mid, after_t, max(1, min(limit, 50000)))
        if not rows and mid in hub.missions and hub.missions[mid].telemetry_hist:
            rows = list(hub.missions[mid].telemetry_hist)
        return [dict(t=t, **d) for t, d in rows]

    @app.get("/api/v1/missions/{mid}/events")
    def events(mid: str):
        ms = need_mission(mid)
        with ms.lock:
            return list(ms.events)

    @app.get("/api/v1/missions/{mid}/leaks")
    def leaks(mid: str):
        ms = need_mission(mid)
        with ms.lock:
            return dict(points=list(ms.leaks), unit="dimensionless", source="algorithm interface")

    @app.get("/api/v1/missions/{mid}/defects")
    def defects(mid: str):
        ms = need_mission(mid)
        with ms.lock:
            return list(ms.defects)

    @app.get("/api/v1/missions/{mid}/gas")
    def gas(mid: str, after_t: float = -1.0):
        ms = need_mission(mid)
        with ms.lock:
            rows = [(t, s, p) for t, s, p in ms.gas if t > after_t]
        return dict(unit="dimensionless", samples=[dict(t=t, signal=s, position=p) for t, s, p in rows])

    @app.get("/api/v1/missions/{mid}/image/{kind}")
    def image(mid: str, kind: str):
        ms = need_mission(mid)
        with ms.lock:
            item = ms.images.get(kind)
        if item is None:
            raise HTTPException(404, "no image yet")
        h, payload = item
        if kind == "rgbd":
            L = struct.unpack_from("<I", payload, 0)[0]
            data = payload[4:4 + L]
        else:
            data = payload
        return Response(data, media_type="image/jpeg", headers={"X-Frame-T": str(h.get("timestamp")), "X-Frame-Id": h.get("frame_id", "")})

    @app.get("/api/v1/vehicles")
    def vehicles():
        out = {}
        for row in store.list_missions():
            v = out.setdefault(row["vehicle_id"] or "unknown", dict(vehicle_id=row["vehicle_id"], missions=0, online=False))
            v["missions"] += 1
        for mid, ms in hub.missions.items():
            if ms.telemetry:
                v = out.setdefault(ms.telemetry.get("vehicle_id", "unknown"), dict(vehicle_id=ms.telemetry.get("vehicle_id"), missions=0, online=False))
                v.update(online=not ms.done, last_t=ms.telemetry.get("t"), state=ms.state, mission_id=mid,
                         position=ms.telemetry.get("position"), battery=ms.telemetry.get("battery"), link=ms.telemetry.get("link"))
        return list(out.values())

    # ------------------------------------------------------------------ truth
    @app.get("/api/v1/truth/{mid}")
    def truth(mid: str):
        if app.state.mode != "evaluation":
            raise HTTPException(403, "truth layer is only available in evaluation mode (POST /api/v1/mode {mode:evaluation})")
        row = store.get_mission(mid)
        if row is None:
            m = legacy.get_mission(mid)
            if m is None:
                raise HTTPException(404, "mission not found")
            return dict(mission_id=mid, truth=m.get("meta", {}).get("truth"), note="仿真真值（离线评估模式）")
        return dict(mission_id=mid, truth=row.get("truth"), note="仿真真值（离线评估模式）")

    @app.get("/api/v1/layers")
    def layers():
        c = legacy.load_json(legacy.PROCESSED / "city_local.json", {})
        n = legacy.load_json(legacy.PROCESSED / "network_synthetic.json", {})
        return [
            dict(id="buildings", name="城市建筑", group="reference", available=bool(c.get("buildings")), note="BD TOPO V3 真实轮廓与高度"),
            dict(id="roads", name="地面道路", group="reference", available=bool(c.get("roads"))),
            dict(id="height", name="建筑高度", group="reference", available=bool(c.get("buildings"))),
            dict(id="usage", name="建筑功能", group="reference", available=bool(c.get("buildings"))),
            dict(id="year", name="建筑年代", group="reference", available=bool(c.get("buildings")), note="BD TOPO 未提供时显示未知"),
            dict(id="grdf", name="GRDF 管网", group="reference", available=bool(c.get("grdf_reference")), note="公开参考管网，埋深/压力/管径未知"),
            dict(id="pipes", name="模拟外墙管网", group="reference", available=bool(n.get("elements")), note="合成参数，非实测"),
            dict(id="cloud", name="实时点云", group="measured", available=any(ms.recon.n for ms in hub.missions.values())),
            dict(id="slam", name="SLAM 地图", group="measured", available=False, note="待 Codex 接入 SLAM 地图数据"),
            dict(id="mesh", name="表面重建", group="measured", available=bool(app.state.meshes)),
            dict(id="trajectory", name="飞行轨迹", group="measured", available=True),
            dict(id="coverage", name="巡检覆盖", group="measured", available=True),
            dict(id="gas", name="气体浓度（示踪）", group="measured", available=any(len(ms.gas) for ms in hub.missions.values()), note="无量纲示踪物"),
            dict(id="leaks", name="泄漏定位", group="measured", available=any(ms.leaks for ms in hub.missions.values())),
            dict(id="defects", name="缺陷标记", group="measured", available=any(ms.defects for ms in hub.missions.values())),
            dict(id="truth", name="仿真真值", group="truth", available=app.state.mode == "evaluation", note="默认关闭，仅评估模式"),
        ]

    # -------------------------------------------------------------------- maps
    @app.get("/api/v1/maps")
    def maps():
        out = []
        for mid, ms in hub.missions.items():
            out.append(dict(mission_id=mid, points=ms.recon.n, recon=ms.recon.meta(), mesh=app.state.meshes.get(mid, {}).get("stats")))
        return out

    def _origin_meta(mid: str):
        o = legacy.load_json(legacy.CONFIGS / "origin.json", {})
        row = store.get_mission(mid) or {}
        ms = hub.get(mid)
        if ms is None and row.get("provider") == "lyoncity_file":
            m = legacy.get_mission(mid)
            fr = m["frames"] if m else []
            trange = [fr[0]["t"], fr[-1]["t"]] if fr else [None, None]
        else:
            trange = ms_time_range(ms)
        return dict(origin=o.get("origin", {}), local_frame=o.get("local_frame", {}), frame_id=row.get("frame_id", "map"), mission_id=mid,
                    source=row.get("source", "simulated" if row.get("provider") == "lyoncity_file" else None), unit="metre",
                    axes="x=East, y=North, z=Up (city local ENU; origin EPSG:2154 840710,6521090, alt 170.34 m NGF-IGN69)",
                    time_range=trange, processing=row.get("stats", {}))

    def ms_time_range(ms):
        if ms is None:
            return [None, None]
        return [ms.recon.stats.first_t, ms.recon.stats.last_t]

    @app.get("/api/v1/maps/{mid}")
    def map_get(mid: str, format: str = "meta", voxel: Optional[float] = None):
        ms = need_mission(mid)
        if format == "meta":
            return dict(mission_id=mid, recon=ms.recon.meta(), mesh=app.state.meshes.get(mid, {}).get("stats"), origin=_origin_meta(mid))
        xyz, rgb, cnt, ft = ms.recon.to_arrays()
        if voxel and voxel > ms.recon.cfg.voxel_m:
            keys = np.floor(xyz / voxel).astype(np.int64)
            _, idx = np.unique(keys, axis=0, return_index=True)
            xyz, rgb, cnt, ft = xyz[idx], rgb[idx], cnt[idx], ft[idx]
        if format == "bin":
            return Response(np.ascontiguousarray(xyz, "<f4").tobytes() + np.ascontiguousarray(rgb, "u1").tobytes(), media_type="application/octet-stream",
                            headers={"X-Count": str(len(xyz)), "X-Encoding": "xyzrgb", "X-Voxel": str(voxel or ms.recon.cfg.voxel_m)})
        raise HTTPException(400, "format must be meta or bin")

    @app.post("/api/v1/maps/{mid}/build")
    def map_build(mid: str):
        """Re-run the incremental reconstructor over every stored point-cloud frame (offline, in a thread)."""
        need_mission(mid)
        ms = hub.get(mid)
        rc = Reconstructor(hub.recon_cfg)
        n = 0
        for _, h, payload in store.frames(mid):
            if h["data_type"] != "pointcloud":
                continue
            xyz, rgb = _decode_cloud(h, payload)
            if xyz is not None and len(xyz):
                rc.integrate(xyz, rgb, int(h["sequence"]), float(h["timestamp"]))
                n += 1
        with ms.lock:
            ms.recon = rc
            ms.revision += 1
        store.upsert_mission(mid, stats=hub.stats(ms))
        return dict(frames=n, recon=rc.meta())

    @app.post("/api/v1/maps/{mid}/mesh")
    def map_mesh(mid: str, body: Optional[dict] = None):
        body = body or {}
        method = body.get("method", "occupancy")
        ms = need_mission(mid)
        xyz, rgb, cnt, _ = ms.recon.to_arrays()
        if len(xyz) < 50:
            raise HTTPException(400, "not enough points to mesh")
        voxel = float(body.get("voxel", 0.1))
        if method == "tsdf":
            # TSDF from a point cloud is not a sensor-depth fusion; refuse and explain.
            raise HTTPException(400, "tsdf 需要 RGB-D 深度帧 (POST /api/v1/reconstruction/{id}/tsdf); 点云请用 occupancy")
        t0 = time.perf_counter()
        verts, faces, conf = occupancy_mesh(xyz, voxel)
        vcol = np.zeros((len(verts), 3), np.uint8)
        if len(verts):
            # nearest measured point colour for each vertex
            from scipy.spatial import cKDTree
            _, j = cKDTree(xyz).query(verts)
            vcol = rgb[j]
        res = dict(vertices=verts, faces=faces, confidence=conf, colors=vcol, method=method, voxel=voxel,
                   stats=dict(vertices=int(len(verts)), triangles=int(len(faces)), seconds=round(time.perf_counter() - t0, 3), voxel_m=voxel,
                              coverage_observed=float(len(np.unique(np.floor(xyz / voxel).astype(np.int64), axis=0))) * voxel ** 3),
                   source_points=int(len(xyz)), origin=_origin_meta(mid))
        app.state.meshes[mid] = res
        return dict(stats=res["stats"], method=method)

    @app.get("/api/v1/maps/{mid}/mesh")
    def map_mesh_get(mid: str, format: str = "glb"):
        res = app.state.meshes.get(mid)
        if not res:
            raise HTTPException(404, "no mesh; POST /api/v1/maps/{id}/mesh first")
        if format == "glb":
            return Response(write_glb(res["vertices"], res["faces"], res["colors"], name="LyonCity occupancy mesh", extras=dict(origin=res["origin"], stats=res["stats"])),
                            media_type="model/gltf-binary", headers={"Content-Disposition": f'attachment; filename="{mid}_mesh.glb"'})
        if format == "obj":
            return Response(write_obj(res["vertices"], res["faces"], res["colors"], [json.dumps(res["stats"])]), media_type="text/plain",
                            headers={"Content-Disposition": f'attachment; filename="{mid}_mesh.obj"'})
        if format == "bin":
            return Response(np.ascontiguousarray(res["vertices"], "<f4").tobytes() + np.ascontiguousarray(res["faces"], "<u4").tobytes(),
                            media_type="application/octet-stream", headers={"X-Vertices": str(len(res["vertices"])), "X-Faces": str(len(res["faces"]))})
        raise HTTPException(400, "format must be glb, obj or bin")

    @app.post("/api/v1/reconstruction/{mid}/tsdf")
    async def tsdf_build(mid: str, body: Optional[dict] = None):
        """TSDF fusion of stored RGB-D frames (needs rgbd frames with intrinsics in the header)."""
        body = body or {}
        need_mission(mid)
        frames = [(h, p) for _, h, p in store.frames(mid) if h["data_type"] == "rgbd"]
        if not frames:
            raise HTTPException(400, "no rgbd frames stored for this mission; TSDF needs RGB-D depth maps + intrinsics (see docs/ROS_BRIDGE_CONTRACT.md)")
        length = body.get("length", [40, 40, 30]); origin = body.get("origin")
        if origin is None:
            xs = np.array([h.get("position", [0, 0, 0]) for h, _ in frames]) if frames[0][0].get("position") else np.zeros((1, 3))
            origin = (xs.min(axis=0) - 15).tolist() if len(xs) else [-20, -20, -2]
        vol = TSDFVolume(origin, length, voxel=float(body.get("voxel", 0.05)), trunc=float(body.get("trunc", 0.3)))
        used = 0
        for h, p in frames:
            K = h.get("intrinsics")
            pose = h.get("pose")
            if not K or not pose:
                continue
            L = struct.unpack_from("<I", p, 0)[0]
            w, hgt = int(h["width"]), int(h["height"])
            depth = np.frombuffer(p, "<u2", w * hgt, offset=4 + L).reshape(hgt, w).astype(np.float32) / 1000.0
            col = None
            if body.get("color", True):
                try:
                    import cv2
                    col = cv2.imdecode(np.frombuffer(p[4:4 + L], np.uint8), cv2.IMREAD_COLOR)[:, :, ::-1]
                except Exception:
                    col = None
            P = np.eye(4); P[:3, :3] = np.array(pose["R"]).reshape(3, 3); P[:3, 3] = pose["t"]
            used += vol.integrate(depth, K, P, col)
        verts, faces, conf = vol.extract_mesh()
        # vertex colour = fused colour of the voxel cell the vertex sits in
        gi = np.clip(((verts - vol.origin) / vol.voxel).astype(int), 0, np.array(vol.dims) - 1) if len(verts) else np.zeros((0, 3), int)
        flat = vol.color.reshape(-1, 3)
        vcol = (flat[(gi[:, 0] * vol.dims[1] + gi[:, 1]) * vol.dims[2] + gi[:, 2]] * 255).astype(np.uint8) if len(verts) else np.zeros((0, 3), np.uint8)
        app.state.meshes[mid + "#tsdf"] = dict(vertices=verts, faces=faces, confidence=conf, colors=vcol, method="tsdf", stats=vol.mesh_stats, origin=_origin_meta(mid))
        return dict(frames_used=used, frames_total=len(frames), **vol.mesh_stats)

    # ------------------------------------------------------------------ export
    @app.get("/api/v1/export")
    def export(mid: str = Query(..., alias="mission_id"), format: str = "ply", layer: str = "cloud", voxel: Optional[float] = None):
        ms = need_mission(mid)
        om = _origin_meta(mid)
        comments = [f"mission {mid}", f"source {om['source']}", f"frame {om['frame_id']}", om["axes"], "unit metre", f"time_range {om['time_range']}",
                    f"processing {json.dumps(om.get('processing', {}), separators=(',', ':'))}", "data_source: simulated sensor data (not a real flight)"]
        if layer == "cloud":
            xyz, rgb, cnt, ft = ms.recon.to_arrays()
            if voxel and voxel > ms.recon.cfg.voxel_m:
                _, idx = np.unique(np.floor(xyz / voxel).astype(np.int64), axis=0, return_index=True)
                xyz, rgb, cnt, ft = xyz[idx], rgb[idx], cnt[idx], ft[idx]
            if format == "ply":
                data = write_ply(xyz, rgb, [("count", cnt, "<u4"), ("first_t", ft, "<f8")], comments)
                return Response(data, media_type="application/octet-stream", headers={"Content-Disposition": f'attachment; filename="{mid}_cloud.ply"'})
            if format == "pcd":
                return Response(write_pcd(xyz, rgb, comments), media_type="application/octet-stream", headers={"Content-Disposition": f'attachment; filename="{mid}_cloud.pcd"'})
            if format == "csv":
                buf = io.StringIO(); w = csv.writer(buf); w.writerow(["x_m", "y_m", "z_m", "r", "g", "b", "count", "first_t"])
                for p, c, k, t in zip(xyz, rgb, cnt, ft):
                    w.writerow([p[0], p[1], p[2], int(c[0]), int(c[1]), int(c[2]), int(k), round(float(t), 3)])
                return Response(buf.getvalue(), media_type="text/csv", headers={"Content-Disposition": f'attachment; filename="{mid}_cloud.csv"'})
            if format == "json":
                return JSONResponse(dict(meta=om, points=[[float(a) for a in p] + [int(v) for v in c] for p, c in zip(xyz[:200000], rgb[:200000])]))
            if format == "glb":
                return Response(write_glb(xyz, None, rgb, extras=dict(origin=om)), media_type="model/gltf-binary", headers={"Content-Disposition": f'attachment; filename="{mid}_cloud.glb"'})
        if layer == "mesh":
            res = app.state.meshes.get(mid)
            if not res:
                raise HTTPException(404, "no mesh; build it first")
            if format == "glb":
                return Response(write_glb(res["vertices"], res["faces"], res["colors"], extras=dict(origin=om, stats=res["stats"])), media_type="model/gltf-binary")
            if format == "obj":
                return Response(write_obj(res["vertices"], res["faces"], res["colors"], comments), media_type="text/plain")
            if format == "ply":
                v, f = res["vertices"], res["faces"]
                data = write_ply(v, res["colors"], [("confidence", res["confidence"], "<f4")], comments)
                if len(f):
                    head = data.split(b"end_header\n", 1)
                    data = head[0] + f"element face {len(f)}\nproperty list uchar uint vertex_indices\nend_header\n".encode() + head[1] + b"".join(struct.pack("<BIII", 3, *map(int, tri)) for tri in f)
                return Response(data, media_type="application/octet-stream")
        if layer == "trajectory":
            rows = store.telemetry(mid, -1, 50000) or list(ms.telemetry_hist)
            if format == "csv":
                buf = io.StringIO(); w = csv.writer(buf); w.writerow(["t", "x_m", "y_m", "z_m", "yaw_deg", "vx", "vy", "vz", "agl_m", "distance_m"])
                for t, d in rows:
                    p = d.get("position") or [None] * 3; v = d.get("velocity") or [None] * 3
                    w.writerow([t, *p, d.get("yaw_deg"), *v, d.get("altitude_agl"), d.get("distance_m")])
                return Response(buf.getvalue(), media_type="text/csv", headers={"Content-Disposition": f'attachment; filename="{mid}_trajectory.csv"'})
            if format == "json":
                return JSONResponse(dict(meta=om, samples=[dict(t=t, **d) for t, d in rows]))
        if layer == "events":
            ev = store.events(mid)
            return JSONResponse(dict(meta=om, events=ev)) if format == "json" else _csv(ev, ["t", "kind", "label"], f"{mid}_events.csv")
        if layer == "gas":
            g = store.samples(mid, "gas")
            rows = [dict(t=t, signal=d.get("signal"), unit=d.get("unit", "dimensionless"), position=d.get("position")) for t, d in g]
            return JSONResponse(dict(meta=om, unit="dimensionless", samples=rows)) if format == "json" else _csv(rows, ["t", "signal", "unit"], f"{mid}_gas.csv")
        if layer == "leaks":
            lk = [dict(t=t, **d) for t, d in store.samples(mid, "leak")]
            return JSONResponse(dict(meta=om, unit="dimensionless", points=lk))
        raise HTTPException(400, "unknown layer/format")

    def _csv(rows, cols, name):
        buf = io.StringIO(); w = csv.writer(buf); w.writerow(cols)
        for r in rows:
            w.writerow([r.get(c) for c in cols])
        return Response(buf.getvalue(), media_type="text/csv", headers={"Content-Disposition": f'attachment; filename="{name}"'})

    # ----------------------------------------------------------------- reports
    @app.post("/api/v1/reports/{mid}")
    def report_create(mid: str):
        from ground_station import report
        need_mission(mid)
        rep = report.build(mid, app)
        app.state.reports[mid] = rep
        return dict(mission_id=mid, html=f"/api/v1/reports/{mid}?format=html", pdf=f"/api/v1/reports/{mid}?format=pdf", json=f"/api/v1/reports/{mid}?format=json")

    @app.get("/api/v1/reports/{mid}")
    def report_get(mid: str, format: str = "html"):
        rep = app.state.reports.get(mid)
        if rep is None:
            report_create(mid)
            rep = app.state.reports[mid]
        if format == "json":
            return JSONResponse(dict(mission_id=mid, sections=rep["sections"], data=rep["data"]))
        if format == "csv":
            rows = [(s["title"], s["summary"]) for s in rep["sections"]]
            return _csv([dict(section=a, summary=b) for a, b in rows], ["section", "summary"], f"{mid}_report.csv")
        if format == "pdf":
            pdf = report.to_pdf(rep["html"], ROOT / "reports" / "sample_inspection_report.pdf" if mid == rep.get("sample") else DATA_V2 / f"{mid}_report.pdf")
            return FileResponse(pdf, media_type="application/pdf", filename=f"{mid}_inspection_report.pdf")
        return Response(rep["html"], media_type="text/html; charset=utf-8")

    # ------------------------------------------------------------- websockets
    @app.websocket("/ws/v1/ingest")
    async def ws_ingest(sock: WebSocket, mission_id: str = "", vehicle_id: str = "", source: str = "live"):
        if not same_origin(sock):
            await sock.close(code=1008); return
        if not mission_id:
            await sock.close(code=1008); return
        source = source if source in ("live", "simulated", "replay") else "live"
        ms = hub.get(mission_id, create_source=source)
        await sock.accept()
        await sock.send_json(dict(type="ready", protocol_version=PROTOCOL_VERSION, mission_id=mission_id, mode=app.state.mode))
        store.upsert_mission(mission_id, status="recording", started_at=store.get_mission(mission_id).get("started_at") or time.time(),
                             vehicle_id=vehicle_id or store.get_mission(mission_id).get("vehicle_id") or "unknown")
        loop = asyncio.get_running_loop()
        last_commit = time.monotonic()
        try:
            while True:
                msg = await sock.receive()
                if msg.get("type") == "websocket.disconnect":
                    break
                data = msg.get("bytes")
                if data is not None:
                    ack = await loop.run_in_executor(None, hub.ingest, ms, data)
                    await sock.send_json(ack)
                    if time.monotonic() - last_commit > 1.0:
                        store.commit(); last_commit = time.monotonic()
                    continue
                try:
                    ctl = json.loads(msg.get("text") or "")
                except (TypeError, ValueError):
                    continue
                if ctl.get("type") == "control" and ctl.get("action") == "finish":
                    store.commit()
                    hub.finish(ms, ctl.get("success"))
                    await sock.send_json(dict(type="finished", mission_id=mission_id, integrity=hub.integrity(ms)))
                    if ctl.get("close", True):
                        break
        except Exception:  # noqa: BLE001
            logging.getLogger("lyoncity").exception("ingest handler error")
        except (WebSocketDisconnect, ConnectionClosed, RuntimeError, ConnectionError):
            pass
        finally:
            store.commit()

    async def _stream(sock, ms, after: int):
        idx = int(after)
        await sock.send_json(ms.meta())
        if idx < ms.out_start:
            for kind, data in ms.snapshot():
                await (sock.send_bytes(data) if kind == "bin" else sock.send_text(data))
            idx = ms.out_start + len(ms.out)
        last_rev = -1; ended = False
        while True:
            with ms.lock:
                new = ms.out[idx - ms.out_start:] if idx >= ms.out_start else []
                idx = ms.out_start + len(ms.out)
                rev = ms.revision
                done = ms.done
            if rev != last_rev:
                await sock.send_json(ms.meta()); last_rev = rev
            for kind, data in new:
                await (sock.send_bytes(data) if kind == "bin" else sock.send_text(data))
                if isinstance(data, str) and '"type":"end"' in data:
                    ended = True
            if done and ended:
                break
            await asyncio.sleep(0.02)

    @app.websocket("/ws/v1/live")
    async def ws_live(sock: WebSocket, mission_id: str = "", after: int = 0):
        if not same_origin(sock) or not mission_id:
            await sock.close(code=1008); return
        ms = hub.get(mission_id)
        if ms is None:
            await sock.close(code=1008); return
        await sock.accept()
        try:
            await _stream(sock, ms, after)
        except Exception:  # noqa: BLE001
            logging.getLogger("lyoncity").exception("websocket handler error")
            return
        except (WebSocketDisconnect, ConnectionClosed, RuntimeError, ConnectionError, OSError):
            return

    @app.websocket("/ws/v1/replay")
    async def ws_replay(sock: WebSocket, mission_id: str = "", speed: float = 8.0, after: int = 0):
        if not same_origin(sock) or not mission_id:
            await sock.close(code=1008); return
        speed = max(0.05, min(200.0, float(speed)))
        await sock.accept()
        try:
            row = store.get_mission(mission_id)
            if row and row.get("provider") != "lyoncity_file":
                await _replay_store(sock, mission_id, speed, int(after))
            else:
                await _replay_lyoncity(sock, mission_id, speed, int(after))
        except Exception:  # noqa: BLE001
            logging.getLogger("lyoncity").exception("websocket handler error")
            return
        except (WebSocketDisconnect, ConnectionClosed, RuntimeError, ConnectionError, OSError):
            return

    async def _replay_store(sock, mid, speed, after):
        """Replay stored frames through a *fresh* state so the reconstructor rebuilds the map frame by frame."""
        from ground_station.hub import MissionState
        rows = store.frames(mid, after_row=after)
        if not rows:
            await sock.send_json(dict(type="error", error="no frames")); return
        row = store.get_mission(mid)
        ms = MissionState(mid, row.get("source") or "simulated", hub.recon_cfg, provider="store")
        ms.state = row.get("state") or "finished"
        ms.persist = False  # replay never re-writes history into the store
        await sock.send_json(ms.meta())
        loop = asyncio.get_running_loop()
        last_t = None
        extras = _stored_json_stream(store, mid, row, rows[0][1].get("timestamp") if after > 0 else None)
        xi = 0
        for rowid, h, payload in rows:
            if last_t is not None:
                wait = (float(h["timestamp"]) - last_t) / speed
                if wait > 0:
                    await asyncio.sleep(wait)
            last_t = float(h["timestamp"])
            while xi < len(extras) and extras[xi][0] <= last_t:
                await sock.send_text(json.dumps(extras[xi][1], ensure_ascii=False))
                xi += 1
            before = ms.out_start + len(ms.out)
            try:
                await loop.run_in_executor(None, hub._dispatch, ms, h, payload)
            except Exception as e:  # noqa: BLE001 — one bad frame must not kill the stream
                await sock.send_json(dict(type="error", error=f"frame {h.get('sequence')} {h.get('data_type')}: {e}"))
                continue
            with ms.lock:
                ms.revision += 1
                new = ms.out[before - ms.out_start:]
            await sock.send_json(ms.meta())
            for kind, data in new:
                await (sock.send_bytes(data) if kind == "bin" else sock.send_text(data))
        ms.done = True
        for _ in range(xi, len(extras)):
            await sock.send_text(json.dumps(extras[_][1], ensure_ascii=False))
        with ms.lock:
            ms.revision += 1
        await sock.send_json(ms.meta())
        await sock.send_json(dict(type="end", mission_id=mid, done=True, last_row=rows[-1][0], frames=len(rows)))
        await sock.close()

    async def _replay_lyoncity(sock, mid, speed, after):
        m = legacy.get_mission(mid)
        if m is None:
            await sock.send_json(dict(type="error", error="mission not found")); return
        meta = json.loads(json.dumps(m["meta"])); meta.pop("truth", None)
        meta.update(type="meta", stream="replay", source="simulated", provider="lyoncity_file", mission_id=mid, state="finished", done=False,
                    pose_frame="local ENU metres: x=East, y=North, z=Up")
        await sock.send_json(meta)
        frames = m["frames"]; dt = float(m["meta"].get("dt", 0.2))
        events = sorted(m["meta"].get("events", []), key=lambda e: e["t"])
        ei = 0
        t0 = time.monotonic()
        import numpy as _np
        for i in range(max(0, after), len(frames)):
            f = frames[i]
            due = t0 + (i - after) * dt / speed
            wait = due - time.monotonic()
            if wait > 0:
                await asyncio.sleep(wait)
            while ei < len(events) and events[ei]["t"] <= f["t"]:
                e = events[ei]; ei += 1
                await sock.send_json(dict(type="event", mission_id=mid, t=e["t"], kind=e["type"], label=e.get("label"), candidate=e.get("candidate")))
                if e["type"] == "candidate":
                    await sock.send_json(dict(type="leak", mission_id=mid, t=e["t"], source="demo_proxy", unit="dimensionless",
                                              points=[dict(id=e.get("candidate"), status="low_confidence", confidence=0.3, source="demo_proxy", position=None)]))
            p = f["p"]
            await sock.send_json(dict(type="telemetry", mission_id=mid, t=f["t"], frame="map", vehicle_id="SUNRAY-150", position=[p[0], p[1], p[2]],
                                      yaw_deg=f.get("yaw"), velocity=[f["v"][0], f["v"][1], 0.0], speed_h=round(math.hypot(f["v"][0], f["v"][1]), 3), speed_v=0.0,
                                      altitude_agl=f.get("agl"), coverage=f.get("cov"), observed_bins=f.get("obs"), total_bins=f.get("tot"), i=i))
            await sock.send_json(dict(type="gas", mission_id=mid, t=f["t"], signal=f.get("tracer"), unit="dimensionless", position=[p[0], p[1], p[2]]))
            pts = f.get("pts") or []
            if pts:
                arr = _np.array([[q[0], q[1], q[2]] for q in pts], "<f4")
                col = _np.array([PT_COLORS.get(int(q[3]) if len(q) > 3 else 1, (220, 225, 232)) for q in pts], "u1")
                h = dict(protocol_version=PROTOCOL_VERSION, mission_id=mid, vehicle_id="SUNRAY-150", sequence=i, timestamp=f["t"], frame_id="map",
                         data_type="pointcloud", encoding="xyzrgb", type="cloud", reset=False, count=-1, n=len(pts), start=-1)
                await sock.send_bytes(encode_frame(h, arr.tobytes() + col.tobytes()))
            quads = f.get("quads") or []
            if quads:
                await sock.send_json(dict(type="surface_patch", mission_id=mid, t=f["t"], quads=quads))
            if i % 50 == 0:
                await sock.send_json(dict(type="progress", mission_id=mid, i=i, total=len(frames)))
        await sock.send_json(dict(type="end", mission_id=mid, done=True, frames=len(frames)))
        await sock.close()

    # ----------------------------------------------------------- static / legacy
    app.mount("/v2", StaticFiles(directory=str(WEB_V2)), name="v2")
    app.mount("/docs", StaticFiles(directory=str(ROOT / "docs")), name="docs")
    app.mount("/legacy", StaticFiles(directory=str(legacy.WEB), html=True), name="legacy")

    @app.get("/")
    def index_v2():
        return FileResponse(WEB_V2 / "index.html")

    @app.get("/legacy/")
    def index_legacy():
        return FileResponse(legacy.WEB / "index.html")

    # keep every legacy route except its "/" index (served above at /legacy/)
    lag = legacy.create_app()
    for r in lag.routes:
        if getattr(r, "path", None) == "/":
            continue
        app.router.routes.append(r)
    return app


def _stored_json_stream(store, mid, row, t_from=None):
    """Stored non-frame records (gas / leak / defect samples, events) as time-ordered live-stream JSON messages.

    History imports keep these in the `samples` / `events` tables rather than as protocol frames, so a
    replay merges them back in by timestamp to reproduce the original live stream."""
    import json as _json
    out = []
    vid, fid = row.get("vehicle_id") or "SUNRAY-150", row.get("frame_id") or "map"

    def base(t, dt):
        return dict(type=dt, mission_id=mid, t=t, vehicle_id=vid, frame_id=fid)

    for t, d in store.samples(mid, "gas"):
        out.append((t, dict(base(t, "gas"), signal=d.get("signal"), position=d.get("position"), unit=d.get("unit", "dimensionless"), label=d.get("label"))))
    leaks = {}
    for t, p in store.samples(mid, "leak"):
        leaks.setdefault(round(t, 6), []).append(p)
    for t, pts in leaks.items():
        out.append((t, dict(base(t, "leak"), points=pts, wind=None, unit="dimensionless")))
    for t, d in store.samples(mid, "defect"):
        out.append((t, dict(base(t, "defect"), **{k: v for k, v in d.items() if k != "type"})))
    for e in store.events(mid):
        t = float(e.get("t", 0))
        out.append((t, dict(base(t, "event"), **{k: v for k, v in e.items() if k not in ("type", "t")})))
    out.sort(key=lambda x: x[0])
    return [x for x in out if t_from is None or x[0] >= t_from]


def _decode_cloud(h, payload):
    enc = h.get("encoding")
    n = len(payload) // (12 if enc == "xyz" else 15 if enc == "xyzrgb" else 16)
    if enc == "sunray-incremental":
        n = int(h.get("n", 0))
        xyz = np.frombuffer(payload, "<f4", n * 3).reshape(n, 3).astype(np.float32)
        rgba = np.frombuffer(payload, "u1", n * 4, offset=n * 12).reshape(n, 4)
        return xyz, np.ascontiguousarray(rgba[:, :3])
    if enc in ("xyz", "xyzrgb", "xyzrgba"):
        xyz = np.frombuffer(payload, "<f4", n * 3).reshape(n, 3).astype(np.float32)
        if enc == "xyz":
            return xyz, None
        if enc == "xyzrgb":
            return xyz, np.frombuffer(payload, "u1", n * 3, offset=n * 12).reshape(n, 3).copy()
        return xyz, np.frombuffer(payload, "u1", n * 4, offset=n * 12).reshape(n, 4)[:, :3].copy()
    return None, None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8830)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--reimport", action="store_true", help="re-run the Sunray-Next / LyonCity history import on start")
    ap.add_argument("--db", type=Path, default=None, help="alternative sqlite path (tests)")
    args = ap.parse_args()
    from ground_station.legacy_import import import_all
    if args.db is None and (args.reimport or not (DATA_V2 / "missions.sqlite3").is_file() or not (DATA_V2 / "IMPORT_DONE")):
        import_all(ROOT)
    app = create_app(db_path=args.db)
    print(f"LyonCity_V2 ground station: http://{args.host}:{args.port}/")
    uvicorn.run(app, host=args.host, port=args.port, log_level="info")


if __name__ == "__main__":
    main()
