"""Inspection report generation (HTML / PDF / CSV / JSON) from stored mission data.

Every report states its data source (simulated / simulated_history / live) and the known limitations.
PDF is produced with the locally installed Chrome (headless --print-to-pdf); no extra Python dependency.
"""
from __future__ import annotations

import html
import json
import math
import subprocess
import tempfile
import time
from pathlib import Path

import numpy as np

LIMITATIONS = [
    "本报告由地面站根据任务记录自动生成；所有飞行均为 PX4 SITL 仿真或软件模拟，不是实飞。",
    "气体读数为无量纲示踪物，不代表 ppm 或 %LEL 等实际气体浓度。",
    "泄漏源位置来自搜索算法输出；仿真真值仅在离线评估模式可见，不参与本报告的巡检结论。",
    "三维重建仅覆盖无人机实际观测到的表面，未观测区域保持空白，不做填充。",
    "GRDF 公开参考管网不含埋深、压力、管径、材质与阀门信息；外墙管网为合成参数。",
]


def _svg_path(points, w=640, h=260, pad=14):
    if not points:
        return f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}"><text x="10" y="20" font-size="12" fill="#888">无数据</text></svg>'
    p = np.asarray(points, float)
    lo, hi = p.min(axis=0), p.max(axis=0)
    span = np.maximum(hi - lo, 1e-6)
    xy = (p[:, :2] - lo[:2]) / span[:2]
    x = pad + xy[:, 0] * (w - 2 * pad)
    y = h - pad - xy[:, 1] * (h - 2 * pad)
    d = " ".join(("M" if i == 0 else "L") + f"{a:.1f},{b:.1f}" for i, (a, b) in enumerate(zip(x, y)))
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" style="background:#f7f8fa;border:1px solid #ddd">'
            f'<path d="{d}" fill="none" stroke="#0e7c9b" stroke-width="1.6"/>'
            f'<circle cx="{x[0]:.1f}" cy="{y[0]:.1f}" r="4" fill="#2a2"/>" '
            f'<circle cx="{x[-1]:.1f}" cy="{y[-1]:.1f}" r="4" fill="#c33"/>'
            f'<text x="{pad}" y="{h - 4}" font-size="11" fill="#666">起点(绿) / 终点(红) · X 跨度 {span[0]:.1f} m · Y 跨度 {span[1]:.1f} m · 坐标: 城市局部 ENU</text></svg>').replace('" ', '"')


def _svg_series(series, w=640, h=180, pad=14, label="signal (dimensionless)"):
    s = [(t, v) for t, v in series if v is not None]
    if not s:
        return f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}"><text x="10" y="20" font-size="12" fill="#888">无数据</text></svg>'
    a = np.asarray(s, float)
    t0, t1 = a[0, 0], a[-1, 0]
    vmax = max(float(a[:, 1].max()), 1e-6)
    x = pad + (a[:, 0] - t0) / max(t1 - t0, 1e-6) * (w - 2 * pad)
    y = h - pad - a[:, 1] / vmax * (h - 2 * pad)
    d = " ".join(("M" if i == 0 else "L") + f"{p:.1f},{q:.1f}" for i, (p, q) in enumerate(zip(x, y)))
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" style="background:#f7f8fa;border:1px solid #ddd">'
            f'<path d="{d}" fill="none" stroke="#b5651d" stroke-width="1.3"/>'
            f'<text x="{pad}" y="16" font-size="11" fill="#666">{label} · 峰值 {vmax:.3f} · {t0:.1f}s – {t1:.1f}s</text></svg>')


def build(mid: str, app) -> dict:
    store = app.state.store
    hub = app.state.hub
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "digital_twin"))
    import station_server as legacy
    row = store.get_mission(mid) or {}
    provider = row.get("provider") or "lyoncity_file"
    source = row.get("source") or "simulated"
    now = time.strftime("%Y-%m-%d %H:%M:%S")
    sections, data = [], {}
    mission_meta = (row.get("meta") or {})
    # ---- 1-2 basic info
    name = row.get("name") or mission_meta.get("name") or mid
    data["mission"] = dict(id=mid, name=name, source=source, provider=provider, state=row.get("state"), vehicle=row.get("vehicle_id"))
    sections.append(dict(title="1. 项目名称及任务编号", summary=f"低空智联——城市燃气管网无人机智慧巡检系统 · 任务 {mid}（{name}）· 无人机 {row.get('vehicle_id')}"))
    # ---- telemetry
    if provider == "lyoncity_file":
        m = legacy.get_mission(mid)
        frames = m["frames"] if m else []
        meta = m["meta"] if m else {}
        t0 = frames[0]["t"] if frames else 0; t1 = frames[-1]["t"] if frames else 0
        positions = [f["p"] for f in frames]
        speeds = [math.hypot(*f["v"]) for f in frames]
        distance = meta.get("route_length_m")
        gas = [(f["t"], f.get("tracer")) for f in frames]
        cov = max((f.get("cov", 0) for f in frames), default=0)
        leaks = [dict(id=e.get("candidate"), status="low_confidence", source="demo_proxy", label=e.get("label"), t=e["t"]) for e in meta.get("events", []) if e["type"] == "candidate"]
        events = [dict(t=e["t"], kind=e["type"], label=e.get("label")) for e in meta.get("events", [])]
        recon = dict(points=sum(len(f.get("pts", [])) for f in frames), surface_patches=sum(len(f.get("quads", [])) for f in frames),
                     facade_bins_total=meta.get("counts", {}).get("facade_bins_total"), facade_bins_observed=meta.get("counts", {}).get("facade_bins_observed"))
        buildings = meta.get("counts", {}).get("quads")
        integrity = dict(note="文件任务（LyonCity V1 JSON），帧数 %d" % len(frames))
        defects = []
    else:
        tel = store.telemetry(mid, -1, 50000)
        positions = [d["position"] for _, d in tel if d.get("position")]
        speeds = [math.hypot(*(d.get("velocity") or [0, 0])[:2]) for _, d in tel]
        t0 = tel[0][0] if tel else 0; t1 = tel[-1][0] if tel else 0
        distance = max((d.get("distance_m") or 0) for _, d in tel) if tel else 0
        gas = [(t, d.get("signal")) for t, d in store.samples(mid, "gas")]
        cov = (mission_meta.get("coverage") or {}).get("all", {}).get("ratio")
        leaks = [dict(d) for _, d in store.samples(mid, "leak")]
        defects = [dict(d) for _, d in store.samples(mid, "defect")]
        events = store.events(mid)
        recon = dict((row.get("stats") or {}), **(hub.get(mid).recon.meta() if hub.get(mid) else {}))
        integrity = hub.integrity(hub.get(mid)) if hub.get(mid) else {}
    data.update(telemetry=dict(t0=t0, t1=t1, samples=len(positions), distance_m=distance, speed_max=max(speeds, default=0), speed_avg=float(np.mean(speeds)) if speeds else 0),
                gas=dict(samples=len(gas), peak=max((v for _, v in gas if v is not None), default=None)), coverage=cov, leaks=leaks, defects=defects, events=events,
                recon={k: v for k, v in recon.items() if k != "config"}, integrity=integrity)
    sections.append(dict(title="2. 巡检时间", summary=f"仿真时间 {t0:.1f} s – {t1:.1f} s（时长 {t1 - t0:.1f} s）· 报告生成 {now}"))
    sections.append(dict(title="3. 巡检区域地图", summary=f"里昂 Vaise 街区（300 m × 300 m，城市局部 ENU，原点 EPSG:2154 840710 / 6521090）；任务轨迹包围盒 "
                        f"X {min(p[0] for p in positions) if positions else 0:.1f}–{max(p[0] for p in positions) if positions else 0:.1f} m，Y {min(p[1] for p in positions) if positions else 0:.1f}–{max(p[1] for p in positions) if positions else 0:.1f} m"
                        + ("（坐标位于 house_3 局部系，城市锚点为假定值）" if row.get("frame_id") == "sunray_house3_local" else "")))
    sections.append(dict(title="4. 飞行轨迹", summary=f"{len(positions)} 个位姿样本，航程 {distance or 0:.1f} m，最大水平速度 {max(speeds, default=0):.2f} m/s", svg=_svg_path(positions)))
    try:
        c = legacy.load_json(legacy.PROCESSED / "city_local.json", {})
        n = legacy.load_json(legacy.PROCESSED / "network_synthetic.json", {})
        bstat = f"{len(c.get('buildings', []))} 栋建筑（{sum(1 for b in c.get('buildings', []) if b.get('is_residential'))} 栋住宅），GRDF 公开参考管网 {len(c.get('grdf_reference', []))} 段，合成外墙管网 {len(n.get('elements', []))} 个元素"
    except Exception:
        bstat = "城市数据不可用"
    sections.append(dict(title="5. 建筑及管网概况", summary=bstat + "；GRDF 管网埋深/压力/管径未知"))
    sections.append(dict(title="6. 巡检覆盖率", summary=(f"立面栅格覆盖率 {cov * 100:.1f} %" if isinstance(cov, float) else "无覆盖率数据（显示未知）")))
    r = data["recon"]
    sections.append(dict(title="7. 实时建图成果", summary=f"融合点云 {r.get('points', r.get('alive', '未知'))} 点（体素 {r.get('voxel_m', '—')} m），离群点剔除 {r.get('points_dropped_outlier', 0)} 点，三角面 {r.get('triangles', '—')}；仅包含已观测表面"))
    sections.append(dict(title="8. 气体浓度变化", summary=f"{len(gas)} 个示踪样本（无量纲），峰值 {data['gas']['peak'] if data['gas']['peak'] is not None else '未知'}", svg=_svg_series(gas)))
    lk = data["leaks"]
    sections.append(dict(title="9. 泄漏源估计结果", summary="\n".join(f"- {x.get('status', '?')}：位置 {x.get('position')}，置信度 {x.get('confidence', '未提供')}，t={x.get('t', '—')} s" for x in lk) or "无泄漏估计"))
    anoms = [e for e in events if e.get("kind") in ("anomaly", "tracer_peak", "candidate", "uncertain")]
    sections.append(dict(title="10. 异常位置及截图", summary="\n".join(f"- t={e['t']:.1f} s {e.get('kind')}：{e.get('label', '')}" for e in anoms[:12]) or "无异常事件" + "（截图需接入 RGB-D/图像流后自动附带）"))
    sections.append(dict(title="11. 缺陷识别结果", summary="\n".join(f"- {d.get('kind')} @ {d.get('position')} 置信度 {d.get('confidence')}" for d in defects) or "未接入缺陷识别结果（显示未知）"))
    tm = data["telemetry"]
    sections.append(dict(title="12. 飞行性能统计", summary=f"时长 {tm['t1'] - tm['t0']:.1f} s · 航程 {tm['distance_m'] or 0:.1f} m · 最大水平速度 {tm['speed_max']:.2f} m/s · 平均 {tm['speed_avg']:.2f} m/s"))
    sections.append(dict(title="13. 未覆盖区域", summary=("未观测立面栅格比例 %.1f %%" % ((1 - cov) * 100) if isinstance(cov, float) else "无覆盖率数据；重建中未观测区域保持空白")))
    sections.append(dict(title="14. 数据来源及局限性", summary="\n".join(f"- {x}" for x in LIMITATIONS + [f"- 数据来源标识：{source}（{'历史仿真记录' if source == 'simulated_history' else '软件模拟'}）"])))
    concl = f"任务 {mid} 完成，记录 {len(positions)} 个位姿、{len(gas)} 个气体样本、{len(events)} 个事件、{len(lk)} 个泄漏估计、{len(defects)} 个缺陷。"
    sections.append(dict(title="15. 巡检结果总结", summary=concl + (" 数据完整性检查通过。" if integrity.get("complete") else " 数据完整性检查：" + ("通过" if integrity.get("complete") else "存在缺口或未结束，见完整性报告") + "。")))
    page = _html(mid, name, source, now, sections)
    return dict(mission_id=mid, html=page, sections=[dict(title=s["title"], summary=s["summary"]) for s in sections], data=data, sample=(mid == "sunray_next_multi2"))


def _html(mid, name, source, now, sections):
    tag = "仿真巡检报告" if source != "live" else "巡检报告"
    body = []
    for s in sections:
        svg = s.get("svg")
        body.append(f'<section><h2>{html.escape(s["title"])}</h2><p>{html.escape(s["summary"]).replace(chr(10), "<br>")}</p>' + (f'<div class="fig">{svg}</div>' if svg else "") + "</section>")
    return f"""<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><title>{tag} {html.escape(mid)}</title>
<style>
body{{font-family:"Microsoft YaHei","Segoe UI",sans-serif;color:#222;margin:0;background:#fff;font-size:12.5px;line-height:1.55}}
header{{background:#0e2233;color:#fff;padding:22px 36px}}header h1{{margin:0 0 6px;font-size:22px}}header div{{opacity:.85}}
main{{max-width:900px;margin:0 auto;padding:24px 36px}}section{{page-break-inside:avoid;margin-bottom:16px}}
h2{{font-size:14px;color:#0e7c9b;border-left:4px solid #0e7c9b;padding-left:8px;margin:0 0 6px}}p{{margin:0;white-space:pre-wrap}}
.fig{{margin-top:8px}}table{{border-collapse:collapse;width:100%}}td,th{{border:1px solid #ccc;padding:4px 6px;font-size:12px}}
.badge{{display:inline-block;background:#c9a227;color:#fff;padding:2px 8px;border-radius:3px;font-size:11px;margin-left:8px}}
footer{{color:#777;font-size:11px;text-align:center;padding:18px}}
</style></head><body>
<header><h1>{tag} · {html.escape(name)}<span class="badge">SIMULATED · 非实飞</span></h1>
<div>任务编号 {html.escape(mid)} · 数据来源 {html.escape(source)} · 生成时间 {now} · LyonCity_V2 地面站</div></header>
<main>{''.join(body)}</main>
<footer>本报告由地面站自动生成，所有数据来自仿真/模拟任务，不得作为实际巡检结论。</footer>
</body></html>"""


def to_pdf(html_text: str, out: Path, chrome: str | None = None) -> Path:
    """Print the HTML to PDF with headless Chrome (no extra Python dependency)."""
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    cands = [chrome] if chrome else []
    cands += [r"C:\Program Files\Google\Chrome\Application\chrome.exe", r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe", r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"]
    exe = next((c for c in cands if c and Path(c).is_file()), None)
    if not exe:
        raise RuntimeError("no Chrome/Edge for PDF printing")
    tmp = Path(tempfile.mkdtemp(prefix="lyoncity_pdf_"))
    src = tmp / "report.html"
    src.write_text(html_text, encoding="utf-8")
    cmd = [exe, "--headless=new", "--disable-gpu", "--no-pdf-header-footer", f"--user-data-dir={tmp / 'prof'}", f"--print-to-pdf={out}", src.as_uri()]
    subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=120, check=False)
    if not out.is_file() or out.stat().st_size < 1000:
        raise RuntimeError("PDF printing failed")
    return out
