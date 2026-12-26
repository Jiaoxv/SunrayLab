"""HTTP API + WebSocket stream tests for the LyonCity ground station.

Starts its own station_server.py on a free local port, exercises every REST
endpoint / export and the WS stream (replay tail, live resume with after=N,
origin/after validation), then shuts the server down. Pure simulation outputs.
"""
from __future__ import annotations

import asyncio
import csv
import io
import json
import math
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

import websockets

ROOT = Path(__file__).resolve().parents[1]
LOGS = ROOT / "logs"
MISSION_ID = "city_patrol_demo"
RESULTS = []
_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def check(name, cond, detail=""):
    RESULTS.append({"name": name, "ok": bool(cond), "detail": str(detail)[:300]})
    print(("PASS " if cond else "FAIL ") + name + ((" | " + str(detail)[:200]) if detail else ""))
    return bool(cond)


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def http(port, path, method="GET"):
    req = urllib.request.Request(f"http://127.0.0.1:{port}{path}", method=method)
    try:
        with _OPENER.open(req, timeout=15) as r:
            return r.status, dict(r.headers), r.read()
    except urllib.error.HTTPError as e:
        return e.code, dict(e.headers), e.read()


def wait_health(port, timeout=25):
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            st, _, body = http(port, "/api/health")
            if st == 200 and json.loads(body).get("ok"):
                return True
        except Exception:  # noqa: BLE001
            pass
        time.sleep(0.25)
    return False


def ws_url(port, query):
    return f"ws://127.0.0.1:{port}/ws/stream?{query}"


async def ws_collect_tail(port, after=2300, speed=48.0):
    origin = f"http://127.0.0.1:{port}"
    url = ws_url(port, f"mode=replay&mission={MISSION_ID}&speed={speed}&after={after}")
    msgs = []
    async with websockets.connect(url, origin=origin, max_size=16 * 1024 * 1024) as ws:
        while True:
            raw = await asyncio.wait_for(ws.recv(), timeout=20)
            m = json.loads(raw)
            msgs.append(m)
            if m.get("type") == "end":
                break
    return msgs


async def ws_expect_closed(port, query, origin):
    url = ws_url(port, query)
    try:
        async with websockets.connect(url, origin=origin, max_size=4 * 1024 * 1024) as ws:
            try:
                raw = await asyncio.wait_for(ws.recv(), timeout=4)
                return {"closed": False, "first": raw[:120]}
            except websockets.exceptions.ConnectionClosed as e:
                code = getattr(e, "code", None)
                if code is None and getattr(e, "rcvd", None) is not None:
                    code = e.rcvd.code
                return {"closed": True, "code": code}
    except Exception as e:  # handshake rejection is also acceptable
        return {"closed": True, "code": None, "handshake_error": type(e).__name__}


async def ws_live_resume(port):
    origin = f"http://127.0.0.1:{port}"
    url = ws_url(port, f"mode=live&mission={MISSION_ID}&speed=48&after=0")
    ws = await websockets.connect(url, origin=origin, max_size=16 * 1024 * 1024)
    first = []
    last_i = -1
    try:
        while True:
            raw = await asyncio.wait_for(ws.recv(), timeout=10)
            m = json.loads(raw)
            first.append(m)
            if m.get("type") == "meta":
                continue
            if m.get("type") == "frame":
                last_i = m["i"]
                if len([x for x in first if x.get("type") == "frame"]) >= 8:
                    break
    finally:
        await ws.close()
    await asyncio.sleep(0.35)
    after = last_i + 1
    url2 = ws_url(port, f"mode=live&mission={MISSION_ID}&speed=48&after={after}")
    resumed = []
    async with websockets.connect(url2, origin=origin, max_size=16 * 1024 * 1024) as ws2:
        while len([x for x in resumed if x.get("type") == "frame"]) < 6:
            raw = await asyncio.wait_for(ws2.recv(), timeout=10)
            m = json.loads(raw)
            resumed.append(m)
    return {"first": first, "last_i": last_i, "after": after, "resumed": resumed}


def main():
    port = free_port()
    logf = open(LOGS / "test_api_ws_server.log", "w", encoding="utf-8")
    proc = subprocess.Popen([sys.executable, str(ROOT / "digital_twin" / "station_server.py"), "--port", str(port)],
                            cwd=str(ROOT), stdout=logf, stderr=subprocess.STDOUT)
    try:
        if not check("server starts and /api/health ok", wait_health(port), f"port {port}"):
            return 1

        # ---------------- HTTP: root + static ----------------
        st, hdr, body = http(port, "/")
        html = body.decode("utf-8")
        check("GET / returns ground-station HTML", st == 200 and "低空智联" in html and "/static/js/app.js" in html and "importmap" in html)
        st, _, js = http(port, "/static/js/app.js")
        check("GET /static/js/app.js (module) served", st == 200 and b"__twin" in js and len(js) > 20000, len(js))
        st, _, css = http(port, "/static/css/style.css")
        check("GET /static/css/style.css served", st == 200 and len(css) > 3000)
        st, _, glb = http(port, "/assets/City.glb")
        check("GET /assets/City.glb served with glTF magic", st == 200 and glb[:4] == b"glTF" and len(glb) == 9816464, len(glb))
        st, _, three = http(port, "/static/vendor/three.module.js")
        check("GET /static/vendor/three.module.js served", st == 200 and len(three) > 500000)
        st, _, _ = http(port, "/api/mission/does_not_exist")
        check("unknown mission -> 404", st == 404, st)
        st, _, _ = http(port, "/api/truth/does_not_exist")
        check("unknown truth mission -> 404", st == 404, st)

        # ---------------- HTTP: API metadata ----------------
        st, _, body = http(port, "/api/health")
        js = json.loads(body)
        check("health lists mission city_patrol_demo", MISSION_ID in js["missions"])
        st, _, body = http(port, "/api/city")
        city = json.loads(body)
        check("/api/city stats: 36 buildings / 14 residential / 256 synthetic / 45 grdf / 127 roads",
              city["stats"]["buildings"] == 36 and city["stats"]["residential"] == 14 and city["stats"]["synthetic_elements"] == 256
              and city["stats"]["grdf_segments"] == 45 and city["stats"]["roads"] == 127, city["stats"])
        check("/api/city origin E/N/alt match configs", city["meta"]["origin"]["E_m"] == 840710.0 and city["meta"]["origin"]["N_m"] == 6521090.0 and city["meta"]["origin"]["altitude_m"] == 170.34)
        check("/api/city network elements 256, served 14", len(city["network"]["elements"]) == 256 and len(city["network"]["served"]) == 14)
        check("/api/city terrain 31x31", city["stats"]["terrain"]["nx"] == 31 and city["stats"]["terrain"]["ny"] == 31)

        st, _, body = http(port, "/api/missions")
        ms = json.loads(body)
        check("/api/missions returns mission list without truth", len(ms) == 1 and ms[0]["id"] == MISSION_ID and "truth" not in ms[0], list(ms[0].keys())[:8])

        st, _, body = http(port, "/api/mission/" + MISSION_ID)
        mj = json.loads(body)
        check("/api/mission strips truth meta and returns 2363 frames", "truth" not in mj["meta"] and len(mj["frames"]) == 2363, len(mj["frames"]))
        check("/api/mission frames carry no truth key", not any("truth" in f for f in mj["frames"]))
        st, _, body = http(port, "/api/mission/" + MISSION_ID + "?truth=1")
        mjt = json.loads(body)
        check("/api/mission?truth=1 returns offline truth meta (2 sources)", [s["id"] for s in mjt["meta"]["truth"]["sources"]] == ["S1", "S2"])

        st, _, body = http(port, "/api/truth/" + MISSION_ID)
        tj = json.loads(body)
        check("/api/truth returns S1 B07 / S2 B03 and offline note", [s["building_id"] for s in tj["truth"]["sources"]] == ["B07", "B03"] and "默认关闭" in tj["note"])

        st, _, body = http(port, "/api/config/origin")
        oj = json.loads(body)
        cfg = json.loads((ROOT / "configs" / "origin.json").read_text(encoding="utf-8"))
        check("/api/config/origin equals configs/origin.json", oj == cfg)

        # ---------------- exports ----------------
        st, hdr, body = http(port, "/api/export/ply?frame=500")
        txt = body.decode("utf-8")
        check("PLY export 200 text/plain", st == 200 and "text/plain" in hdr.get("content-type", "") and txt.startswith("ply\nformat ascii 1.0"), hdr.get("content-disposition"))
        head, data = txt.split("end_header\n", 1)
        nverts = int([ln for ln in head.splitlines() if ln.startswith("element vertex")][0].split()[-1])
        rows = [ln.split() for ln in data.strip().splitlines()]
        check("PLY vertex count matches payload & 6 fields per vertex", nverts == len(rows) and all(len(r) == 6 for r in rows), f"{nverts} vertices")
        traj = [r for r in rows if r[3:6] == ["90", "220", "160"]]
        pts = [r for r in rows if r[3:6] != ["90", "220", "160"]]
        check("PLY trajectory has 501 frames and ends at frames[500].p", len(traj) == 501 and [round(float(v), 3) for v in traj[-1][:3]] == mj["frames"][500]["p"], traj[-1][:3])
        check("PLY contains ground/facade/pipe-hit colors (0,1,2)", all(any(r[3:6] == c for r in pts) for c in (["150", "150", "150"], ["220", "225", "232"], ["255", "180", "20"])), f"{len(pts)} unique scene points")
        st, _, body = http(port, "/api/export/ply?frame=500&kind=lidar")
        check("PLY kind=lidar excludes pipe hits (type 2)", st == 200 and b"255 180 20" not in body)

        st, _, body = http(port, "/api/export/geojson?frame=500&layer=all")
        gj = json.loads(body)
        by_layer = {}
        for f in gj["features"]:
            by_layer[f["properties"]["layer"]] = by_layer.get(f["properties"]["layer"], 0) + 1
        n_quads_500 = sum(len(f.get("quads", [])) for f in mj["frames"][:501])
        check("GeoJSON FeatureCollection with synthetic 256 / grdf 45 / buildings 36 / survey quads",
              gj["type"] == "FeatureCollection" and by_layer.get("synthetic_gas") == 256 and by_layer.get("grdf_reference") == 45
              and by_layer.get("buildings") == 36 and by_layer.get("survey_surface_patch") == n_quads_500, by_layer)
        grdf_f = [f for f in gj["features"] if f["properties"]["layer"] == "grdf_reference"]
        check("GeoJSON GRDF depth/diameter/pressure/material are null (unknown)",
              all(f["properties"]["depth_m"] is None and f["properties"]["diameter_mm"] is None and f["properties"]["pressure"] is None and f["properties"]["material"] is None for f in grdf_f))
        syn_f = [f for f in gj["features"] if f["properties"]["layer"] == "synthetic_gas"]
        check("GeoJSON synthetic tagged source=synthetic, linestrings/points valid", all(f["properties"]["source"] == "synthetic" and f["geometry"]["type"] in ("LineString", "Point") for f in syn_f))
        check("GeoJSON notes local ENU origin metadata", "origin_EPSG2154_E" in gj["properties"] and "local ENU" in gj["properties"]["coordinate_note"])

        st, _, body = http(port, "/api/export/csv?frame=500")
        rdr = list(csv.reader(io.StringIO(body.decode("utf-8"))))
        check("CSV export header + 501 rows", st == 200 and len(rdr) == 502 and rdr[0][:4] == ["t_s", "x_m", "y_m", "z_m"], f"{len(rdr)} rows")
        check("CSV last row matches frame 500", abs(float(rdr[-1][0]) - mj["frames"][500]["t"]) < 1e-6 and abs(float(rdr[-1][1]) - mj["frames"][500]["p"][0]) < 1e-3)

        st, _, body = http(port, "/api/export/nav")
        rdr = list(csv.reader(io.StringIO(body.decode("utf-8"))))
        n_expected = len(mj["frames"][::5])
        check("NAV CSV WGS84 export rows = frames[::5]", st == 200 and len(rdr) == n_expected + 1 and rdr[0] == ["name", "type", "lat", "lon", "alt_m_ngf69", "x_local_m", "y_local_m", "z_local_m"], f"{len(rdr) - 1} rows")
        lat0, lon0 = float(rdr[1][2]), float(rdr[1][3])
        check("NAV first row WGS84 near origin (45.7749, 4.8109)", abs(lat0 - 45.774900408) < 0.003 and abs(lon0 - 4.810876342) < 0.004, f"lat {lat0:.6f} lon {lon0:.6f}")
        lastlat, lastlon = float(rdr[-1][2]), float(rdr[-1][3])
        check("NAV coordinates stay within 300 m window (~0.004 deg)", abs(lastlat - 45.7749) < 0.005 and abs(lastlon - 4.8109) < 0.006, f"lat {lastlat:.5f} lon {lastlon:.5f}")

        # ---------------- WebSocket ----------------
        msgs = asyncio.run(ws_collect_tail(port, after=2300, speed=48.0))
        types = [m["type"] for m in msgs]
        frames = [m for m in msgs if m["type"] == "frame"]
        meta = msgs[0]
        end = msgs[-1]
        check("WS replay after=2300: meta first, 63 frames, end last", types[0] == "meta" and types[-1] == "end" and len(frames) == 63, f"types {types[:2]}..{types[-1]} frames {len(frames)}")
        check("WS replay frames contiguous from after=2300 to 2362", [f["i"] for f in frames] == list(range(2300, 2363)), f"{frames[0]['i']}..{frames[-1]['i']}")
        check("WS meta has after=2300, no truth key; frames have no truth key", meta.get("after") == 2300 and "truth" not in meta and all("truth" not in f for f in frames), meta.get("stream_mode"))
        check("WS end message reports frames=2363 sent=2363 done=true", end.get("frames") == 2363 and end.get("sent") == 2363 and end.get("done") is True, end)
        check("WS meta declares local ENU pose_frame", "local ENU" in meta.get("pose_frame", ""), meta.get("pose_frame", "")[:80])

        res = asyncio.run(ws_live_resume(port))
        first_frames = [m for m in res["first"] if m["type"] == "frame"]
        resumed_frames = [m for m in res["resumed"] if m["type"] == "frame"]
        check("WS live: meta + >=8 paced frames received", res["first"][0]["type"] == "meta" and len(first_frames) >= 8 and res["first"][0].get("stream_mode") == "live", f"first idx {first_frames[0]['i']}..{first_frames[-1]['i']}")
        check("WS live reconnect: meta resent first, after=last+1", res["resumed"][0]["type"] == "meta" and res["resumed"][0].get("after") == res["after"], res["resumed"][0].get("after"))
        check("WS live resume sends frames from after onwards contiguously", [f["i"] for f in resumed_frames[:6]] == list(range(res["after"], res["after"] + 6)), [f["i"] for f in resumed_frames[:6]])
        check("WS live resume frames carry no truth", all("truth" not in f for f in resumed_frames))

        bad_origin = asyncio.run(ws_expect_closed(port, f"mode=replay&mission={MISSION_ID}&speed=48&after=2360", "http://evil.example"))
        check("WS rejects foreign Origin (1008)", bad_origin.get("closed") and bad_origin.get("code") in (1008, None), bad_origin)
        bad_after = asyncio.run(ws_expect_closed(port, f"mode=replay&mission={MISSION_ID}&speed=48&after=-1", f"http://127.0.0.1:{port}"))
        check("WS rejects negative after (1008)", bad_after.get("closed") and bad_after.get("code") in (1008, None), bad_after)
        bad_mission = asyncio.run(ws_expect_closed(port, f"mode=replay&mission=nope&speed=48&after=0", f"http://127.0.0.1:{port}"))
        check("WS rejects unknown mission (1008)", bad_mission.get("closed") and bad_mission.get("code") in (1008, None), bad_mission)

        failed = [r for r in RESULTS if not r["ok"]]
        print(f"\n=== API/WS tests: {len(RESULTS) - len(failed)}/{len(RESULTS)} passed, {len(failed)} failed ===")
        rep = {"suite": "api_ws", "passed": len(RESULTS) - len(failed), "total": len(RESULTS), "failed": failed, "results": RESULTS, "port": port}
        (ROOT / "reports" / "test_api_ws.json").write_text(json.dumps(rep, ensure_ascii=False, indent=1), encoding="utf-8")
        return 1 if failed else 0
    finally:
        try:
            proc.terminate()
            proc.wait(timeout=8)
        except Exception:  # noqa: BLE001
            proc.kill()
        logf.close()


if __name__ == "__main__":
    sys.exit(main())
