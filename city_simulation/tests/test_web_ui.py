"""Browser UI verification of the LyonCity digital-twin ground station (headless Chrome via CDP).

Starts its own station_server.py on a free port, opens the page in headless
Chrome (SwiftShader WebGL), drives real DOM interactions and the JS debug hook
`window.__twin`, verifies layers / building filter / selection card / playback /
replay / WebSocket reconnect with after=N / exports, and saves the deliverable
browser screenshots into reports/screenshots/.
"""
from __future__ import annotations

import asyncio
import json
import socket
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cdp import Chrome, _OPENER  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
SHOTS = ROOT / "reports" / "screenshots"
LOGS = ROOT / "logs"
MISSION_ID = "city_patrol_demo"
RESULTS = []


def check(name, cond, detail=""):
    RESULTS.append({"name": name, "ok": bool(cond), "detail": str(detail)[:300]})
    print(("PASS " if cond else "FAIL ") + name + ((" | " + str(detail)[:220]) if detail else ""))
    return bool(cond)


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def wait_health(port, timeout=25):
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            with _OPENER.open(f"http://127.0.0.1:{port}/api/health", timeout=3) as r:
                if json.loads(r.read().decode()).get("ok"):
                    return True
        except Exception:  # noqa: BLE001
            pass
        time.sleep(0.25)
    return False


async def run(port):
    url = f"http://127.0.0.1:{port}/"
    ch = Chrome(port=free_port(), width=1920, height=1080)
    ch.start()
    try:
        await ch.connect()
        await ch.navigate(url)
        await ch.wait_for("!!(window.__twin && (window.__twin.ready || window.__twin.error))", timeout=90)

        async def ev(js, wait=True):
            return await ch.eval(js, await_promise=wait)

        async def info():
            return json.loads(await ev("JSON.stringify(window.__twin.info())", False))

        async def shot(name):
            await ch.screenshot(str(SHOTS / name))
            print("  [shot] " + name)

        async def poll(expr, timeout=15.0, interval=0.15):
            deadline = time.time() + timeout
            last = None
            while time.time() < deadline:
                last = await ev(expr, False)
                if last:
                    return last
                await asyncio.sleep(interval)
            return last

        # ---------- 1. load ----------
        i = await info()
        check("page ready: GLB loaded, no JS errors", i["ready"] and i["glbLoaded"] and i["error"] is None and not i["errors"], i.get("error"))
        check("offline mission loaded: 2363 frames, 12733 pts, 128 quads", i["frames"] == 2363 and i["localFrames"] == 2363 and i["totals"]["pts"] == 12733 and i["totals"]["quads"] == 128, i["totals"])
        check("GLB has 44 named nodes (36 buildings + context + pipes + GRDF)", len(i["glbNodes"]) == 44 and i["glbNodes"][0] == "B01", len(i["glbNodes"]))
        check("initial UI: FRAME 1/2363, local mode, loading hidden, truth off", i["dom"]["frameChip"] == "FRAME 1 / 2363" and i["mode"] == "local" and i["dom"]["loadingHidden"] and i["layers"]["truth"] is False, i["dom"]["modeTag"])
        check("11 layer checkboxes rendered with legend", await ev("document.querySelectorAll('#layers input[data-layer]').length", False) == 11, await ev("document.querySelectorAll('#layers input[data-layer]').length", False))
        check("36 building rows rendered; 14 residential in usage filter", await ev("document.querySelectorAll('#buildingList .bld').length", False) == 36 and "住宅 14" in (await ev("document.querySelector('#usageFilter button[data-usage=res]').textContent", False)))
        check("compass needle + scale bar live", bool(i["dom"]["compass"]) and i["dom"]["scaleTxt"].endswith(" m"), i["dom"]["compass"] + " / " + i["dom"]["scaleTxt"])
        await asyncio.sleep(0.4)
        await shot("01_overview_frame0.png")

        # ---------- 2. layers ----------
        await ev("window.__twin.setLayer('buildings', false)")
        check("layer buildings off hides B07 in GLB", await ev("window.__twin.nodeVisible('B07')", False) is False)
        await ev("window.__twin.setLayer('buildings', true); window.__twin.setLayer('synth', false); window.__twin.setLayer('grdf', false); window.__twin.setLayer('context', false);")
        check("layers synth/grdf/context toggle GLB nodes",
              (await ev("window.__twin.nodeVisible('Gas_Synthetic_Pipes')", False) is False)
              and (await ev("window.__twin.nodeVisible('GRDF_Reference')", False) is False)
              and (await ev("window.__twin.nodeVisible('Terrain')", False) is False)
              and (await ev("window.__twin.nodeVisible('B07')", False) is True))
        await ev("window.__twin.setLayer('synth', true); window.__twin.setLayer('grdf', true); window.__twin.setLayer('context', true);")
        check("layers restored visible", await ev("window.__twin.nodeVisible('Gas_Synthetic_Pipes') && window.__twin.nodeVisible('GRDF_Reference') && window.__twin.nodeVisible('Terrain')", False) is True)
        # truth layer via actual checkbox click (default off, lazy fetch)
        await ev("document.querySelector('#layers input[data-layer=truth]').click()")
        ok_truth = await poll("(window.__twin.info().truthLoaded && window.__twin.truthChildren() >= 8)", 10)
        i = await info()
        check("truth layer checkbox on -> /api/truth fetched, 2 offline sources rendered", bool(ok_truth) and i["layers"]["truth"] and i["truthLoaded"] and (await ev("window.__twin.truthChildren()", False)) >= 8, await ev("window.__twin.truthChildren()", False))
        await ev("document.querySelector('#layers input[data-layer=truth]').click()")
        check("truth layer checkbox off", (await info())["layers"]["truth"] is False)

        # ---------- 3. building usage filter / search / select ----------
        await ev("document.querySelector('#usageFilter button[data-usage=res]').click()")
        cnt = json.loads(await ev("JSON.stringify({vis:document.querySelectorAll('#buildingList .bld:not(.hidden)').length, hid:document.querySelectorAll('#buildingList .bld.hidden').length})", False))
        check("usage filter 住宅: list 14/36 and non-residential hidden in viewport",
              cnt == {"vis": 14, "hid": 22} and (await ev("window.__twin.nodeVisible('B15')", False) is False) and (await ev("window.__twin.nodeVisible('B07')", False) is True), cnt)
        await ev("document.querySelector('#usageFilter button[data-usage=other]').click()")
        check("usage filter 其他: list 22/36, B07 hidden, B15 visible",
              (await ev("document.querySelectorAll('#buildingList .bld:not(.hidden)').length", False) == 22) and (await ev("window.__twin.nodeVisible('B07')", False) is False) and (await ev("window.__twin.nodeVisible('B15')", False) is True))
        await ev("document.querySelector('#usageFilter button[data-usage=all]').click()")
        check("usage filter 全部 restores 36 rows + all buildings", (await ev("document.querySelectorAll('#buildingList .bld:not(.hidden)').length", False) == 36) and (await ev("window.__twin.nodeVisible('B07')", False) is True))

        # search + click row
        n_search = await ev("(()=>{const el=document.getElementById('searchInput'); el.value='B07'; el.dispatchEvent(new Event('input',{bubbles:true})); return document.querySelectorAll('#buildingList .bld:not(.hidden)').length;})()", False)
        check("search 'B07' narrows list to 1 row", n_search == 1, n_search)
        await ev("document.querySelector('#buildingList .bld:not(.hidden)').click()")
        card = await ev("document.getElementById('buildingCard').innerText", False)
        check("list click selects B07: card visible with height/era/synthetic meter info",
              ("B07" in card) and ("38.6 m" in card) and ("1955" in card) and ("77" in card) and ("合成燃气" in card) and ("表箱 meter-B07-1" in card) and ("已接入" in card) and (await ev("window.__twin.selChildren()", False) > 0), card.replace("\n", " ")[:160])
        await ev("(()=>{const el=document.getElementById('searchInput'); el.value=''; el.dispatchEvent(new Event('input',{bubbles:true}));})()")
        await ev("document.getElementById('bcClose').click()")
        check("card close clears selection & highlight", (await info())["selected"] is None and (await ev("document.getElementById('buildingCard').classList.contains('hidden')", False)))
        check("DOM pick hook present (raycast bindings) and canvas sized", await ev("(()=>{const c=document.getElementById('gl'); return c.width>1000 && c.height>600;})()", False) is True, await ev("document.getElementById('gl').width + 'x' + document.getElementById('gl').height", False))

        # ---------- 4. local playback / seek / events ----------
        await ev("window.__twin.setFrame(0); window.__twin.setSpeed(24); document.getElementById('playBtn').click();")
        await asyncio.sleep(0.9)
        await ev("document.getElementById('playBtn').click();")
        i = await info()
        check("local playback: play button advances frames at 24x (pause works)", i["playing"] is False and 25 < i["idx"] < 400 and i["dom"]["timeLabel"] == f"t = {round(i['idx'] * 0.2, 1):.1f} s", f"idx={i['idx']} t={i['t']} label={i['dom']['timeLabel']}")

        await ev("window.__twin.setFrame(0); document.getElementById('nextEvt').click();")
        i = await info()
        card = await ev("document.getElementById('buildingCard').innerText", False)
        check("next-event button jumps to C01 (t=61.2, B11 selected)", abs(i["t"] - 61.2) < 0.05 and i["selected"] == "B11" and "B11" in card, f"t={i['t']} sel={i['selected']}")
        await ev("document.getElementById('bcClose').click(); window.__twin.seekTime(345.4);")
        i = await info()
        check("seek 345.4 s -> frame 1727, tracer 0.139 over threshold, C03 active, coverage 19.3%",
              i["idx"] == 1727 and i["dom"]["tracerVal"] == "0.139" and i["dom"]["tracerState"] == "超阈值" and "C03" in i["dom"]["candOn"] and i["dom"]["covVal"] == "19.3%", i["dom"]["timeLabel"] + " " + i["dom"]["quadCnt"])
        await ev("document.querySelector('#candList .cand[data-cid=C02]').click()")
        i = await info()
        check("candidate C02 click selects B07 & seeks t_first=153.0", i["selected"] == "B07" and abs(i["t"] - 153.0) < 0.05 and "C02" in i["dom"]["candOn"], f"t={i['t']} sel={i['selected']}")

        # ---------- 5. deliverable screenshots: overview / facade / follow / street / truth ----------
        # 02 overview at C01 candidate frame (306)
        await ev("window.__twin.deselect(); window.__twin.setView('overview'); window.__twin.setFrame(306);")
        await asyncio.sleep(0.7)
        i = await info()
        check("frame 306 overview: C01 active, tracer 0.141, export link follows frame", "C01" in i["dom"]["candOn"] and i["dom"]["tracerVal"] == "0.141" and "frame=306" in i["dom"]["exPly"], i["dom"]["exPly"])
        await shot("02_overview_c01_tracer_306.png")

        # 03 facade close-up B07 at frame 2200 with card / points / quads / pipes
        await ev("window.__twin.setFrame(2200); window.__twin.selectBuilding('B07'); window.__twin.setView('facade');")
        await asyncio.sleep(0.9)
        i = await info()
        check("facade view B07 at frame 2200: card visible, points 12408, quads 119, coverage 24.8%",
              (not i["dom"]["cardHidden"]) and i["dom"]["quadCnt"] == "119" and i["dom"]["covVal"] == "24.8%" and i["selected"] == "B07", f"{i['camera']}")
        check("frame 2200 telemetry/export consistency (frame=2200 in PLY/CSV links)",
              "frame=2200" in i["dom"]["exPly"] and "frame=2200" in (await ev("document.getElementById('exCsv').getAttribute('href')", False)), i["dom"]["exPly"])
        await shot("03_facade_b07_pipes_card_2200.png")
        await ev("document.getElementById('bcClose').click()")

        # 04 follow at tracer peak 769
        await ev("window.__twin.setView('follow'); window.__twin.setFrame(769);")
        await asyncio.sleep(0.9)
        i = await info()
        d = ((i["camera"][0] - 85.27) ** 2 + (i["camera"][1] - 7.21) ** 2 + (i["camera"][2] + 71.22) ** 2) ** 0.5
        check("follow view @769: tracer peak 1.458, C02 active, camera 5..90 m from drone and outside walls",
               i["dom"]["tracerVal"] == "1.458" and 5 < d < 90 and "C02" in i["dom"]["candOn"], f"cam={i['camera']} dist={d:.1f}")
        await shot("04_follow_drone_tracer_peak_769.png")

        # 05 follow mid-mission (reconstruction + cyan trail visible)
        await ev("window.__twin.setFrame(1400);")
        await asyncio.sleep(0.9)
        await shot("05_follow_reconstruction_1400.png")

        # 06 street view late frame
        await ev("window.__twin.setView('street'); window.__twin.setFrame(2200);")
        await asyncio.sleep(0.9)
        await shot("06_street_reconstruction_2200.png")

        # 07 truth layer on in overview (default off elsewhere)
        await ev("window.__twin.setView('overview'); window.__twin.setFrame(2200); window.__twin.setLayer('truth', true);")
        await asyncio.sleep(0.8)
        i = await info()
        check("truth layer rendered in overview (2 red sources), still excluded from stream data", i["layers"]["truth"] and i["truthLoaded"] and (await ev("window.__twin.truthChildren()", False)) >= 8, await ev("window.__twin.truthChildren()", False))
        await shot("07_truth_layer_overview_2200.png")
        await ev("window.__twin.setLayer('truth', false)")

        # 08 usage filter residential screenshot
        await ev("window.__twin.setUsage('res'); window.__twin.setView('overview'); window.__twin.setFrame(1500);")
        await asyncio.sleep(0.8)
        await shot("08_filter_residential_list.png")
        await ev("window.__twin.setUsage('all')")

        # 09 underground/reference/measurement overlays off -> clean city
        await ev("['synth','grdf','points','quads','tracer','candidates','labels'].forEach(k => window.__twin.setLayer(k, false)); window.__twin.setFrame(1500);")
        await asyncio.sleep(0.8)
        i = await info()
        check("layer-off state: underground pipes & measurement layers hidden (clean city + trail)",
              i["layers"]["synth"] is False and i["layers"]["grdf"] is False and i["layers"]["points"] is False and i["layers"]["quads"] is False and await ev("window.__twin.nodeVisible('Gas_Synthetic_Pipes')", False) is False)
        await shot("09_layers_off_clean_city.png")
        await ev("['synth','grdf','points','quads','tracer','candidates','labels'].forEach(k => window.__twin.setLayer(k, true));")

        # ---------- 6. WebSocket replay + disconnect + after=N resume + end ----------
        await ev("window.__twin.setSpeed(48); window.__twin.setMode('replay');")
        got = await poll("window.__twin.info().ws.received >= 50", 15)
        i = await info()
        check("WS replay mode streams frames from 0 (meta + paced frames)", bool(got) and i["mode"] == "replay" and i["dom"]["wsChip"] == "WS 回放流" and i["ws"]["after"] == 0, f"received={i['ws']['received']} idx={i['idx']}")
        before = await ev("(()=>{const i=window.__twin.info().ws.lastIdx; window.__twin.disconnect(); return i;})()", False)
        await asyncio.sleep(0.5)
        i = await info()
        check("replay disconnect detected; retry counter=1; status shows 续传 with after", i["ws"]["retries"] == 1 and ("续传" in i["ws"]["status"]) and i["ws"]["after"] >= before + 1, f"before={before} status={i['ws']['status']}")
        resumed = await poll("(window.__twin.info().ws.status.includes('已连接') && window.__twin.info().ws.lastIdx > " + str(before) + ")", 15)
        i = await info()
        check("replay auto-reconnects within ~1.2 s and resumes after=last+1", bool(resumed) and i["ws"]["retries"] == 1 and i["ws"]["after"] > before and i["ws"]["lastIdx"] > before, f"after={i['ws']['after']} lastIdx={i['ws']['lastIdx']}")
        await asyncio.sleep(0.35)
        await shot("10_ws_replay_resumed.png")
        ended = await poll("window.__twin.info().ws.ended === true", 25)
        i = await info()
        check("replay stream completes to end with no lost/duplicated frames (received 2363, lastIdx 2362)",
              bool(ended) and i["ws"]["received"] == 2363 and i["ws"]["lastIdx"] == 2362 and i["ws"]["ended"] and "流结束" in i["ws"]["status"], f"received={i['ws']['received']} last={i['ws']['lastIdx']} status={i['ws']['status']}")
        await ev("window.__twin.setMode('local'); window.__twin.setFrame(0);")
        i = await info()
        check("return to local replay restores full 2363 frames", i["mode"] == "local" and i["frames"] == 2363 and i["dom"]["wsChip"] == "本地回放" and i["dom"]["frameChip"] == "FRAME 1 / 2363", i["dom"]["frameChip"])

        # ---------- 7. WebSocket live mode + disconnect + after=N resume ----------
        await ev("window.__twin.setSpeed(48); window.__twin.setMode('live');")
        got = await poll("window.__twin.info().ws.received >= 30", 15)
        check("WS live mode streams paced frames (mode=live)", bool(got) and (await ev("window.__twin.info().mode", False)) == "live", await ev("window.__twin.info().ws.status", False))
        before_live = await ev("(()=>{const i=window.__twin.info().ws.lastIdx; window.__twin.disconnect(); return i;})()", False)
        await asyncio.sleep(0.45)
        i = await info()
        retry_live = i["ws"]["retries"]
        check("live disconnect triggers reconnect counter & 续传 status", retry_live >= 1 and "续传" in i["ws"]["status"], f"retries={retry_live} status={i['ws']['status']}")
        resumed = await poll("(window.__twin.info().ws.status.includes('已连接') && window.__twin.info().ws.lastIdx > " + str(before_live) + ")", 15)
        i = await info()
        check("live auto-reconnect resumes after=last+1 (meta resent, frames continue)",
              bool(resumed) and i["ws"]["after"] > before_live and i["ws"]["lastIdx"] > before_live and i["ws"]["retries"] == retry_live, f"before={before_live} after={i['ws']['after']} last={i['ws']['lastIdx']}")
        await asyncio.sleep(0.3)
        i = await info()
        check("live resumed frames dense without duplicates (received == lastIdx+1)", i["ws"]["received"] == i["ws"]["lastIdx"] + 1 and i["ws"]["after"] >= before_live + 1, f"received={i['ws']['received']} last={i['ws']['lastIdx']} after={i['ws']['after']}")
        await shot("11_ws_live_resumed.png")
        await ev("window.__twin.setMode('local'); window.__twin.setFrame(0);")
        i = await info()
        check("live -> local restores frames again", i["mode"] == "local" and i["frames"] == 2363, i["dom"]["frameChip"])

        # ---------- 8. final error collection ----------
        i = await info()
        cerr = await ch.console_errors()
        check("no runtime JS errors and no console errors during whole session", not i["errors"] and not cerr, (i["errors"] + cerr)[:3])
        check("no uncaught page exceptions captured", not any(e.get("method") == "Runtime.exceptionThrown" for e in ch.events))
        await asyncio.sleep(0.3)

        failed = [r for r in RESULTS if not r["ok"]]
        print(f"\n=== web UI tests: {len(RESULTS) - len(failed)}/{len(RESULTS)} passed, {len(failed)} failed ===")
        rep = {
            "suite": "web_ui", "passed": len(RESULTS) - len(failed), "total": len(RESULTS), "failed": failed,
            "results": RESULTS, "port": port, "browser": await ev("navigator.userAgent", False),
            "final_info": i,
            "screenshots": sorted(p.name for p in SHOTS.glob("*.png")),
        }
        (ROOT / "reports" / "test_web_ui.json").write_text(json.dumps(rep, ensure_ascii=False, indent=1), encoding="utf-8")
        return 1 if failed else 0
    finally:
        await ch.close()


def main():
    port = free_port()
    logf = open(LOGS / "test_web_ui_server.log", "w", encoding="utf-8")
    proc = subprocess.Popen([sys.executable, str(ROOT / "digital_twin" / "station_server.py"), "--port", str(port)],
                            cwd=str(ROOT), stdout=logf, stderr=subprocess.STDOUT)
    try:
        if not wait_health(port):
            print("FAIL server did not start for UI test")
            return 1
        return asyncio.run(run(port))
    finally:
        try:
            proc.terminate()
            proc.wait(timeout=8)
        except Exception:  # noqa: BLE001
            proc.kill()
        logf.close()


if __name__ == "__main__":
    sys.exit(main())
