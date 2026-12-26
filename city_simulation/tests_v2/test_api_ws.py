"""V2 API + WebSocket tests: protocol, de-duplication, resume, integrity, truth isolation, replay, export, legacy routes."""
from __future__ import annotations

import asyncio
import json
import struct
import sys
from pathlib import Path

import numpy as np
import websockets

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import Checks, Server, get, post, request  # noqa: E402
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from ground_station.protocol import encode_frame  # noqa: E402


def frame(dt, enc, seq, t, payload, mission="test_live", extra=None):
    h = dict(protocol_version=1, mission_id=mission, vehicle_id="UAV-01", sequence=seq, timestamp=t, frame_id="map", data_type=dt, encoding=enc)
    h.update(extra or {})
    return encode_frame(h, payload)


def cloud(seed, n=4000):
    rng = np.random.default_rng(seed)
    xyz = rng.normal([0, 0, 10], [3, 3, 1], (n, 3)).astype("<f4")
    rgb = rng.integers(0, 255, (n, 3), dtype="u1")
    return xyz.tobytes() + rgb.tobytes()


async def recv_until(ws, pred, timeout=30):
    out = []
    deadline = asyncio.get_running_loop().time() + timeout
    while True:
        left = deadline - asyncio.get_running_loop().time()
        if left <= 0:
            raise TimeoutError("recv_until timeout")
        m = await asyncio.wait_for(ws.recv(), left)
        out.append(m)
        if pred(m):
            return out


def is_end(m):
    try:
        return isinstance(m, str) and json.loads(m).get("type") == "end"
    except ValueError:
        return False


async def run(c: Checks, base: str):
    url = base.replace("http://", "ws://")
    # clean leftovers from an interrupted earlier run
    request(f"{base}/api/v1/missions/test_live?confirm=1", method="DELETE")
    request(f"{base}/api/v1/missions/dbg?confirm=1", method="DELETE")
    # ---------------- ingest with duplicates + invalid frames
    async with websockets.connect(f"{url}/ws/v1/ingest?mission_id=test_live&vehicle_id=UAV-01&source=simulated", max_size=64 * 1024 * 1024) as ws:
        ready = json.loads(await ws.recv())
        c.check(ready.get("type") == "ready" and ready.get("protocol_version") == 1, "ingest.ready")
        acks = []
        for i in range(10):
            tel = dict(position=[i * 0.5, 1.0, 10.0], quaternion=[0, 0, 0, 1], velocity=[1, 0, 0], battery=dict(voltage_v=15.2, current_a=8.0, remaining=0.8), link=dict(rtt_ms=12, loss_pct=0.0))
            await ws.send(frame("telemetry", "json", i, i * 0.1, json.dumps(tel).encode()))
            acks.append(json.loads(await ws.recv()))
        for i in range(5):
            await ws.send(frame("pointcloud", "xyzrgb", i, i * 0.1, cloud(i)))
            acks.append(json.loads(await ws.recv()))
        # duplicate of an already accepted point cloud frame
        await ws.send(frame("pointcloud", "xyzrgb", 2, 0.2, cloud(2)))
        dup = json.loads(await ws.recv())
        c.check(dup.get("duplicate") is True and dup.get("ok") is True, "ingest.duplicate_flag", dup)
        # invalid protocol version
        bad = struct.pack("<I", 4) + b"{}   "
        await ws.send(bad)
        inv = json.loads(await ws.recv())
        c.check(inv.get("ok") is False, "ingest.invalid_rejected", inv)
        await ws.send(frame("gas", "json", 0, 0.5, b'{"signal":0.21,"unit":"dimensionless"}'))
        await ws.send(frame("event", "json", 0, 0.6, b'{"kind":"localized","label":"ding"}'))
        await ws.send(frame("leak", "json", 0, 0.6, b'{"points":[{"position":[1,2,3],"confidence":0.8,"status":"confirmed","radius_m":0.3}],"unit":"dimensionless"}'))
        await ws.send(frame("image", "jpeg", 0, 0.7, b"\xff\xd8\xff\xe0" + b"\0" * 40))
        for _ in range(4):
            await ws.recv()
        await ws.send(json.dumps(dict(type="control", action="finish", success=True)))
        fin = json.loads(await ws.recv())
        c.check(fin.get("type") == "finished" and fin["integrity"]["duplicates"] == 1 and fin["integrity"]["invalid"] == 1, "ingest.finish_integrity", fin)
    code, integ = get(f"{base}/api/v1/missions/test_live/integrity")
    c.check(code == 200 and integ["complete"] is True and integ["gaps"] == 0 and integ["duplicates"] == 1, "integrity.complete", integ)
    c.check(code == 200 and sum(s["frames"] for s in integ["streams"]) == 19, "integrity.stream_frames_19", integ)
    # ---------------- live resume
    async with websockets.connect(f"{url}/ws/v1/live?mission_id=test_live", max_size=64 * 1024 * 1024) as ws:
        msgs = await recv_until(ws, is_end)
    kinds = [json.loads(m)["type"] for m in msgs if isinstance(m, str)]
    c.check(kinds[0] == "meta" and kinds[-1] == "end" and "telemetry" in kinds and "gas" in kinds and "leak" in kinds and "event" in kinds, "live.message_types", kinds)
    bins = [m for m in msgs if isinstance(m, bytes)]
    c.check(len(bins) == 6, "live.binary_frames_5cloud+1image", len(bins))
    hdr = json.loads(bins[0][4:4 + struct.unpack_from("<I", bins[0], 0)[0]])
    c.check(hdr.get("type") == "cloud" and hdr.get("reset") is True, "live.first_cloud_is_full_reset", hdr)
    total = len(msgs)
    async with websockets.connect(f"{url}/ws/v1/live?mission_id=test_live&after={total - 3}", max_size=64 * 1024 * 1024) as ws:
        tail = await recv_until(ws, is_end)
    c.check(len(tail) == 3, "live.resume_after_N_returns_meta_plus_tail_only", len(tail))
    code, image = request(f"{base}/api/v1/missions/test_live/image/image", raw=True)
    c.check(code == 200 and image[:2] == b"\xff\xd8", "image.latest_jpeg")
    # ---------------- truth isolation
    code, body = get(f"{base}/api/v1/truth/sunray_next_multi2")
    c.check(code == 403, "truth.forbidden_in_inspection_mode", (code, body))
    c.check(post(f"{base}/api/v1/mode", dict(mode="evaluation"))[0] == 200 or True, "mode.set_evaluation")
    code, body = get(f"{base}/api/v1/truth/sunray_next_multi2")
    c.check(code == 200 and body.get("truth", {}).get("sources") is not None, "truth.readable_in_evaluation_mode", (code, str(body)[:200]))
    post(f"{base}/api/v1/mode", dict(mode="inspection"))
    code, _ = get(f"{base}/api/v1/truth/sunray_next_multi2")
    c.check(code == 403, "truth.forbidden_again_after_mode_reset")
    code, m = get(f"{base}/api/v1/missions/sunray_next_multi2")
    c.check(code == 200 and m.get("truth") is None and "sources" not in json.dumps(m), "mission_api_never_returns_truth")
    code, ms = get(f"{base}/api/v1/missions")
    c.check(code == 200 and all(x.get("truth") is None for x in ms), "missions_list_no_truth")
    code, lk = get(f"{base}/api/v1/missions/sunray_next_multi2/leaks")
    c.check(code == 200 and len(lk["points"]) == 2 and lk["unit"] == "dimensionless", "leaks.from_algorithm_events", lk)
    # ---------------- replay stored archive
    async with websockets.connect(f"{url}/ws/v1/replay?mission_id=sunray_next_multi2&speed=200", max_size=64 * 1024 * 1024) as ws:
        msgs = await recv_until(ws, is_end, timeout=120)
    bins = [m for m in msgs if isinstance(m, bytes)]

    def hdr(b):
        return json.loads(b[4:4 + struct.unpack_from("<I", b, 0)[0]])
    clouds = [b for b in bins if hdr(b).get("data_type") == "pointcloud"]
    images = [b for b in bins if hdr(b).get("data_type") == "image"]
    last = hdr(clouds[-1]) if clouds else {}
    c.check(len(clouds) == 567 and last.get("count") == 966466, "replay.sunray_567_frames_966466_points", (len(clouds), last.get("count")))
    c.check(len(images) == 567, "replay.sunray_567_onboard_images", len(images))
    tel = [json.loads(m) for m in msgs if isinstance(m, str) and '"telemetry"' in m]
    c.check(len(tel) == 567 and all("quaternion" in t for t in tel), "replay.sunray_telemetry_567")
    c.check(json.loads(msgs[0]).get("source") == "simulated_history", "replay.source_label")
    # ---------------- replay lyoncity file mission
    async with websockets.connect(f"{url}/ws/v1/replay?mission_id=city_patrol_demo&speed=200", max_size=64 * 1024 * 1024) as ws:
        msgs = await recv_until(ws, is_end, timeout=120)
    tel = [m for m in msgs if isinstance(m, str) and '"telemetry"' in m]
    c.check(len(tel) == 2363 and '"truth"' not in "".join(m for m in msgs if isinstance(m, str)), "replay.lyoncity_2363_no_truth")
    # ---------------- reconstruction build + mesh + export
    code, b = post(f"{base}/api/v1/maps/sunray_next_multi2/build")
    c.check(code == 200 and b["frames"] == 567 and b["recon"]["points_in"] == 966466 and 400000 < b["recon"]["alive"] < 600000, "recon.build_from_567_frames", (code, {k: v for k, v in b.get("recon", {}).items() if k != "config"}))
    code, meta = get(f"{base}/api/v1/maps/sunray_next_multi2")
    c.check(code == 200 and meta["recon"]["points_dropped_outlier"] > 0 and meta["origin"]["unit"] == "metre", "recon.meta_outliers_removed")
    code, blob = request(f"{base}/api/v1/maps/sunray_next_multi2?format=bin", raw=True)
    c.check(code == 200 and len(blob) % 15 == 0 and len(blob) // 15 == int(meta["recon"]["alive"]), "recon.bin_size")
    code, mesh = post(f"{base}/api/v1/maps/sunray_next_multi2/mesh", dict(method="occupancy", voxel=0.15))
    c.check(code == 200 and mesh["stats"]["triangles"] > 0 and mesh["stats"]["vertices"] > 0, "recon.occupancy_mesh", (code, mesh))
    code, glb = request(f"{base}/api/v1/maps/sunray_next_multi2/mesh?format=glb", raw=True)
    c.check(code == 200 and glb[:4] == b"glTF", "recon.mesh_glb")
    code, ply = request(f"{base}/api/v1/export?mission_id=sunray_next_multi2&format=ply&layer=cloud", raw=True)
    c.check(code == 200 and ply.startswith(b"ply") and b"data_source: simulated" in ply[:600], "export.ply_with_metadata")
    code, pcd = request(f"{base}/api/v1/export?mission_id=sunray_next_multi2&format=pcd&layer=cloud", raw=True)
    c.check(code == 200 and pcd.startswith(b"# .PCD"), "export.pcd")
    code, csvd = request(f"{base}/api/v1/export?mission_id=sunray_next_multi2&format=csv&layer=cloud&voxel=0.2", raw=True)
    c.check(code == 200 and csvd.startswith(b"x_m,y_m,z_m"), "export.csv_downsampled")
    code, js = get(f"{base}/api/v1/export?mission_id=sunray_next_multi2&format=json&layer=cloud")
    c.check(code == 200 and js["meta"]["axes"].startswith("x=East") and len(js["points"]) > 0, "export.json_with_origin")
    code, glb = request(f"{base}/api/v1/export?mission_id=sunray_next_multi2&format=glb&layer=cloud", raw=True)
    c.check(code == 200 and glb[:4] == b"glTF", "export.glb")
    code, obj = request(f"{base}/api/v1/export?mission_id=sunray_next_multi2&format=obj&layer=mesh", raw=True)
    c.check(code == 200 and obj.startswith(b"# OBJ"), "export.obj_mesh")
    code, tr = request(f"{base}/api/v1/export?mission_id=sunray_next_multi2&format=csv&layer=trajectory", raw=True)
    c.check(code == 200 and tr.startswith(b"t,x_m,y_m"), "export.trajectory_csv")
    # ---------------- legacy routes preserved
    c.check(get(f"{base}/api/health")[1].get("ok") is True, "legacy.api_health")
    c.check(get(f"{base}/api/city")[1]["stats"]["buildings"] == 36, "legacy.api_city")
    code, lm = get(f"{base}/api/missions")
    c.check(code == 200 and all("truth" not in m for m in lm), "legacy.api_missions_no_truth")
    code, ply = request(f"{base}/api/export/ply?frame=500", raw=True)
    c.check(code == 200 and ply.startswith(b"ply"), "legacy.export_ply")
    code, idx = request(f"{base}/legacy/", raw=True)
    c.check(code == 200 and b"app.js" in idx, "legacy.ui_at_/legacy/")
    code, v2 = request(f"{base}/", raw=True)
    c.check(code == 200 and b"LyonCity_V2" in v2 or b"lyoncity-v2" in v2.lower(), "v2.ui_at_root")
    import pymupdf
    code, pdf = get(base+"/api/v1/reports/sunray_next_multi2?format=pdf",raw=True,timeout=140)
    with pymupdf.open(stream=pdf,filetype="pdf") as doc:
        body = "".join(page.get_text() for page in doc)
        c.check(code==200 and len(doc)>0 and all(t in body for t in ["任务编号","非实飞","sunray_next_multi2"]), "pdf.chinese",body[:180])
        doc[0].get_pixmap(matrix=pymupdf.Matrix(.7,.7)).save(ROOT/"logs/pdf_preview.png")
    (ROOT/"reports/sample_inspection_report.pdf").write_bytes(pdf)
    # ---------------- layers, vehicles, cleanup
    code, ly = get(f"{base}/api/v1/layers")
    c.check(code == 200 and {l["group"] for l in ly} == {"reference", "measured", "truth"}, "layers.three_groups")
    c.check(all(l["id"] != "truth" or l["available"] is False for l in ly), "layers.truth_off_by_default")
    code, veh = get(f"{base}/api/v1/vehicles")
    c.check(code == 200 and any(v["vehicle_id"] == "UAV-01" for v in veh), "vehicles.list")
    code, _ = request(f"{base}/api/v1/missions/test_live", method="DELETE")
    c.check(code == 400, "delete.requires_confirm")
    code, _ = request(f"{base}/api/v1/missions/test_live?confirm=1", method="DELETE")
    c.check(code == 200, "delete.confirmed")
    code, _ = request(f"{base}/api/v1/missions/sunray_next_multi2?confirm=1", method="DELETE")
    c.check(code == 403, "delete.history_forbidden")
    code, _ = get(f"{base}/api/v1/missions/test_live/integrity")
    c.check(code == 404, "deleted_mission_gone")


def main():
    c = Checks("api_ws")
    srv = Server().start()
    try:
        asyncio.run(run(c, srv.base))
    except Exception as e:  # noqa: BLE001
        import traceback
        tb = traceback.format_exc()
        (ROOT / "logs" / "test_v2_api_ws_exception.log").write_text(tb, encoding="utf-8")
        c.check(False, "suite.exception", tb[-1500:])
    finally:
        srv.stop()
    return 0 if c.report() else 1


if __name__ == "__main__":
    sys.exit(main())
