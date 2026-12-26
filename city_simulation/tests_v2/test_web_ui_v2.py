"""Browser verification of the V2 ground-station UI (headless Chrome via CDP).

Starts ground_station/server.py on a free port (temporary SQLite backup), opens http://127.0.0.1:<port>/ in
headless Chrome (SwiftShader WebGL), drives the Vue app through real DOM events and the debug
hook window.__LYON, and saves the deliverable screenshots into reports/screenshots_v2/.
"""
from __future__ import annotations

import asyncio
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tests"))
sys.path.insert(0, str(ROOT / "tests_v2"))
from cdp import Chrome  # noqa: E402
from common import Checks, Server, free_port, request  # noqa: E402

SHOTS = ROOT / "reports" / "screenshots_v2"
PAGES = ["overview", "flight", "twin", "patrol", "mapping", "gas", "defects", "devices", "history", "analytics", "reports", "settings"]


async def run(srv, C):
    base = srv.base
    ch = Chrome(port=free_port(), width=1920, height=1080)
    ch.start()
    try:
        await ch.connect()
        await ch.navigate(base + "/")
        try:
            await ch.wait_for("window.__LYON_READY === true", timeout=90)
            C.check(True, "page loads (city GLB + Vue app mounted)")
        except Exception as e:  # noqa: BLE001
            C.check(False, "page loads (city GLB + Vue app mounted)", e)
        await asyncio.sleep(1.5)

        async def ev(js, wait=True):
            try:
                return await ch.eval(js, await_promise=wait)
            except Exception as e:  # noqa: BLE001 — on a frozen page, dump what the main thread is doing
                if "CDP timeout" in str(e) or isinstance(e, (TimeoutError, asyncio.TimeoutError)):
                    try:
                        await ch.send("Profiler.enable", timeout=10)
                        await ch.send("Profiler.start", timeout=10)
                        await asyncio.sleep(4)
                        prof = (await ch.send("Profiler.stop", timeout=60))["profile"]
                        nodes = {n["id"]: n for n in prof["nodes"]}
                        cnt = {}
                        for smp in prof["samples"]:
                            fr = nodes[smp]["callFrame"]
                            k = fr["functionName"] + " @" + str(fr["url"])[-24:] + ":" + str(fr["lineNumber"])
                            cnt[k] = cnt.get(k, 0) + 1
                        print("PAGE FROZEN at:", js[:120])
                        for k, v in sorted(cnt.items(), key=lambda x: -x[1])[:10]:
                            print("   ", v, k)
                    except Exception as e2:  # noqa: BLE001
                        print("profile failed:", e2)
                raise

        async def shot(name):
            await ch.screenshot(str(SHOTS / name))

        async def gop(pid):
            await ev(f"window.__LYON.go('{pid}')")
            await asyncio.sleep(0.45)

        async def poll(expr, timeout=15.0, interval=0.2):
            t0 = time.time()
            last = None
            while time.time() - t0 < timeout:
                last = await ev(expr, False)
                if last:
                    return last
                await asyncio.sleep(interval)
            return last

        S = "window.__LYON.S"
        SC = "window.__LYON.scene"
        info = await ev(f"(() => {{ const s = {S}; return {{ nav: document.querySelectorAll('.sidenav button').length, canv: document.querySelector('#view3d canvas').width, missions: s.missions.length, city: s.city.buildings.length, layers: s.layers.length, glb: Object.keys(window.__LYON.scene.glbNodes).length, fps: s.fps }}; }})()")
        C.check(info and info["nav"] == 12 and info["canv"] > 1000, "12 navigation pages and WebGL canvas rendered", info)
        C.check(info and info["city"] == 36 and info["glb"] >= 40 and info["layers"] >= 15, "city model 36 buildings, GLB nodes, layer list", info)
        C.check(await ev(f"{S}.ui.view") == "local" and await ev(f"{S}.mode") == "REPLAY", "auto-starts replay of Sunray-Next history in local view")
        await ev("window.__LYON.go('twin')")
        await asyncio.sleep(0.4)
        groups = await ev("[...document.querySelectorAll('.layer-grid .layer-col')].length")
        C.check(groups == 3, "twin page: layer panel shows three data tiers (Reference / Measured / Truth)", groups)

        # ---------- replay stream: point cloud, images, telemetry, leaks ----------
        got = await poll(f"{S}.cloudCount > 300000", 60)
        st = await ev(f"(() => {{ const s = {SC}; return {{ sCount: s.sCount, fCount: s.fCount, pts: s.sunrayPts.visible, mesh: s.sunrayMesh.visible, img: !!{S}.imageUrl, tel: {S}.tel.position, traj: s.trajN }}; }})()")
        C.check(bool(got) and st["sCount"] > 300000 and st["img"] and st["traj"] > 5, "replay streams incremental point cloud, camera image and trajectory", st)
        await asyncio.sleep(1.0)
        await shot("01_overview_replay_local.png")

        # ---------- layers & colour modes ----------
        await ev(f"{S}.layerOn.buildings = false")
        await asyncio.sleep(0.3)
        C.check(await ev(f"{SC}.glbNodes.B07.visible") is False, "layer toggle hides buildings")
        await ev(f"{S}.layerOn.buildings = true; {S}.layerOn.pipes = false; {S}.layerOn.grdf = false")
        await asyncio.sleep(0.3)
        C.check(await ev(f"{SC}.glbNodes.Gas_Synthetic_Pipes.visible") is False and await ev(f"{SC}.groups.grdf.visible") is False, "layer toggle hides synthetic pipes and GRDF reference")
        await ev(f"{S}.layerOn.pipes = true; {S}.layerOn.grdf = true; {S}.layerOn.cloud = false")
        await asyncio.sleep(0.3)
        C.check(await ev(f"{SC}.groups.cloud.visible") is False and await ev(f"{SC}.groups.sunray.visible") is False, "layer toggle hides measured point cloud")
        await ev(f"{S}.layerOn.cloud = true; window.__LYON.setColorMode('height')")
        await asyncio.sleep(0.3)
        mat = await ev(f"(() => {{ const n = {SC}.buildingNodes.B07; let m = null; n.traverse((o) => {{ if (o.isMesh && !m) m = o.material; }}); return m !== {SC}.origMat.get({SC}.buildingNodes.B07.children[0] || {{}}) && m.emissiveIntensity > 0; }})()")
        C.check(bool(mat), "colour mode 'height' applies emissive height material to buildings")
        await ev("window.__LYON.setColorMode('usage'); window.__LYON.go('twin')")
        await asyncio.sleep(0.4)
        await shot("02_twin_layers_usage.png")
        await ev("window.__LYON.setColorMode('none')")

        # ---------- views / ortho / 2D ----------
        await ev("window.__LYON.setView('top')")
        await asyncio.sleep(0.5)
        C.check(await ev(f"{S}.ui.ortho") is True and await ev(f"{SC}.isOrtho") is True, "top view switches to orthographic camera")
        await shot("03_twin_top_ortho.png")
        await ev("window.__LYON.setView('facade'); window.__LYON.selectBuilding('B07'); window.__LYON.setView('facade')")
        await asyncio.sleep(0.5)
        C.check(await ev(f"{S}.selected && {S}.selected.id") == "B07" and await ev(f"{SC}.groups.outline.children.length") > 0, "facade view + building selection outline", await ev(f"{S}.selected && {S}.selected.id"))
        await shot("04_twin_facade_b07.png")
        await ev("window.__LYON.selectBuilding(null); window.__LYON.setView('follow')")
        await asyncio.sleep(0.8)
        await shot("05_flight_follow.png")
        await ev("window.__LYON.setView('fpv')")
        await asyncio.sleep(0.8)
        await shot("06_flight_fpv.png")

        # ---------- timeline seek ----------
        await ev(f"{S}.ui.dockTab = 'timeline'; window.__LYON.seek(150)")
        await asyncio.sleep(1.0)
        seek = await ev(f"(() => {{ const l = {S}.logLines; return l.slice(-3).map((x) => x.text).join(' | '); }})()")
        C.check("跳转" in str(seek) and await ev(f"window.__LYON.stream.after") > 0, "timeline seek restarts replay at the requested frame (after=N)", seek)
        await poll(f"{S}.cloudCount > 100000", 30)

        # ---------- gas page ----------
        await ev("window.__LYON.go('gas')")
        await asyncio.sleep(0.4)
        await ev(f"{S}.ui.gasSlice = true")
        await asyncio.sleep(0.5)
        gas = await ev(f"(() => ({{ n: {S}.gas.length, pts: {SC}.groups.gas.children.length, slice: !!{SC}.groups.gas.children.find((c) => c.name === 'gas-slice-estimate') }}))()")
        C.check(gas["n"] > 100 and gas["slice"], "gas page: dimensionless tracer samples + estimated slice heatmap", gas)
        await shot("07_gas_slice.png")
        await ev(f"{S}.ui.gasSlice = false")

        # ---------- data pages ----------
        for pid, name in [("patrol", "08_patrol_alerts.png"), ("mapping", "09_mapping.png"), ("defects", "10_defects.png"), ("devices", "11_devices.png"),
                          ("history", "12_history.png"), ("analytics", "13_analytics.png"), ("reports", "14_reports.png"), ("settings", "15_settings.png")]:
            await gop(pid)
            if pid in ("devices", "history", "analytics", "reports", "settings"):
                vis = await ev(f"(() => {{ const d = [...document.querySelectorAll('.datapage')].find((e) => e.offsetParent !== null); return d ? d.innerText.length : 0; }})()")
                C.check(vis > 50, f"data page {pid} renders content", vis)
            await shot(name)
        await gop("history")
        await ev(f"{S}.missions.forEach((m) => window.__LYON.compare(m))")
        await asyncio.sleep(1.0)
        rows = await ev("[...document.querySelectorAll('.datapage table')].pop().querySelectorAll('tr').length")
        C.check(await ev(f"{S}.compareList.length") == 2 and rows >= 5, "history page compares two missions", rows)
        await shot("12_history_compare.png")

        # ---------- evaluation mode & truth isolation ----------
        code0, body0 = request(base + "/api/v1/truth/sunray_next_multi2")
        C.check(code0 == 403, "truth endpoint is 403 in inspection mode", f"{code0} {body0}")
        await gop("settings")
        await ev("document.querySelector('.fld.row button.btn').click()")
        await asyncio.sleep(1.2)
        code1, body1 = request(base + "/api/v1/truth/sunray_next_multi2")
        C.check(code1 == 200 and body1.get("truth"), "evaluation mode unlocks truth endpoint", f"{code1}")
        await ev("window.__LYON.go('twin'); " + S + ".layerOn.truth = true")
        await asyncio.sleep(1.2)
        tn = await ev(f"{SC}.groups.truth.children.length")
        C.check(tn >= 2 and await ev(f"{SC}.groups.truth.visible") is True, "truth layer renders simulated sources only when enabled", tn)
        await shot("16_twin_truth_layer.png")
        await ev(f"{S}.layerOn.truth = false")
        await gop("settings")
        await ev("document.querySelector('.fld.row button.btn').click()")
        await asyncio.sleep(1.0)
        code2, _ = request(base + "/api/v1/truth/sunray_next_multi2")
        C.check(code2 == 403 and await ev(f"{S}.layerOn.truth") is False, "back to inspection mode: truth closed again")

        # ---------- report generation ----------
        await ev("window.__LYON.selectMission(window.__LYON.S.missions.find((m) => m.id === 'sunray_next_multi2')); window.__LYON.go('reports'); window.__LYON.genReport()")
        await asyncio.sleep(6.0)
        rep = await ev(f"(() => ({{ n: ({S}.report || []).length, url: {S}.reportUrl }}))()")
        C.check(rep["n"] >= 10, "report centre generates the inspection report (>= 10 sections)", rep)
        await shot("14_reports_generated.png")

        await gop("mapping")
        await ev("window.__LYON.stream.close(); void 0")
        n = await ev("""(async()=>{let l=window.__LYON,r=await l.api('POST','/api/v1/maps/'+l.S.mission.id+'/build'); await l.refreshMap(r); return r.recon.alive})()""")
        C.check(n>400000,"offline reconstruction in browser",n)
        await ev("window.__LYON.buildMesh()")
        C.check(await ev(f"{SC}.meshObj?.geometry.index.count>0 && {S}.meshReady"),"surface generated")
        await ev("window.__LYON.loadMesh()")
        await gop("twin")
        for label in ("实时点云","表面重建"):
            C.check(await ev("[...document.querySelectorAll('.layer label')].some(l=>l.textContent.includes('"+label+"')&&!l.querySelector('input').disabled)"),label+" enabled")
        await shot("17_mesh.png")
        await ev("window.__LYON.setView('top');window.__LYON.toggleMeasure()")
        await asyncio.sleep(.8)
        dist=await ev("""(()=>{let l=window.__LYON,s=l.scene,c=s.renderer.domElement,r=c.getBoundingClientRect();
          for(let y=.2;y<.85;y+=.08)for(let x=.2;x<.85;x+=.04){
            for(let k of ['pointerdown','pointerup'])c.dispatchEvent(new PointerEvent(k,{clientX:r.x+x*r.width,clientY:r.y+y*r.height,button:0}));
            if(l.S.measure)return l.S.measure.dist
          }return 0})()""")
        C.check(dist>0,"two surface picks",dist)
        await ev("window.__LYON.toggleMeasure()")
        for fmt,magic in zip(['ply','pcd','glb','obj','csv','json'],['ply','#','glTF','# OBJ','x_m','{']):
            sig=await ev("""(async()=>{let r=await fetch(window.__LYON.exportUrl('%s')),b=await r.arrayBuffer();return r.ok&&b.byteLength>1000?new TextDecoder().decode(b.slice(0,10)):''})()"""%fmt)
            C.check(sig.startswith(magic),"browser export "+fmt,sig)
        # ---------- mission lifecycle (temporary, deleted afterwards) ----------
        await gop("overview")
        await ev("window.__LYON.newMission()")
        await asyncio.sleep(1.2)
        mid = await ev(f"{S}.mission && {S}.mission.id")
        C.check(bool(mid) and str(mid).startswith("mission_"), "new mission created in pending state", mid)
        import subprocess
        await ev("window.__LYON.live()")
        proc=subprocess.Popen([sys.executable,'examples/send_telemetry.py','--mission',mid,'--url',base,'--duration','8'])
        C.check(await poll("window.__LYON.stream.n>1",10),"example telemetry visible")
        cursor=await ev("window.__LYON.stream.n")
        await ev("window.__LYON.stream.ws.close()")
        C.check(await poll(f"window.__LYON.stream.connected && !window.__LYON.stream.ws.url.endsWith('after=0') && window.__LYON.stream.n>{cursor}",10),"live reconnect resumes after cursor")
        proc.wait(20)
        await ev("window.__LYON.finishMission()")
        await asyncio.sleep(1.0)
        st = await ev(f"(() => {{ const m = {S}.missions.find((x) => x.id === '{mid}'); return m && (m.state || m.status); }})()")
        C.check(st in ("finished", "aborted", "complete"), "finish command closes the mission", st)
        C.check(await ev("document.querySelector('#app').classList.contains('x')") is False and await ev(f"{S}.ui.left") is True, "default layout: left / right / dock panels open")
        await ev(f"{S}.ui.left = false; {S}.ui.right = false; {S}.ui.dock = false")
        await asyncio.sleep(0.4)
        cls = await ev("document.querySelector('#app').className")
        C.check("left-collapsed" in cls and "right-collapsed" in cls and "dock-collapsed" in cls, "panels collapse via state", cls)
        await ev(f"{S}.ui.left = true; {S}.ui.right = true; {S}.ui.dock = true")
        await ev("document.body.dispatchEvent(new KeyboardEvent('keydown', { key: '3', bubbles: true }))")
        await asyncio.sleep(0.3)
        C.check(await ev(f"{S}.page") == "twin", "hotkey 3 opens the twin page", await ev(f"{S}.page"))

        # ---------- errors ----------
        errs = await ev("window.__LYON.errors")
        cerr = await ch.console_errors()
        C.check(not errs and not cerr, "no runtime JS errors / console errors during the session", (errs + cerr)[:3])
        return C.report(extra=dict(browser=await ev("navigator.userAgent", False), screenshots=sorted(p.name for p in SHOTS.glob("*.png"))))
    finally:
        await ch.close()


def main():
    C = Checks("web_ui_v2")
    srv = Server(log="logs/test_v2_ui_server.log").start()
    try:
        ok = asyncio.run(run(srv, C))
    finally:
        srv.stop()
    return ok


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
