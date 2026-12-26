"""Static comparison page for separately archived flights and replay windows."""
import json,csv,sys
from pathlib import Path

def write(base,dirs):
    parts=[]
    for folder in dirs:
        name=folder.relative_to(base).as_posix()
        metric=json.loads((folder/'verification.json').read_text())
        checks=json.loads((folder/'check.json').read_text())
        wind=metric['wind'][0]
        def number(x):return '未确认' if x is None else f'{x:.3f} m'
        title='正向来流' if wind==0 else '叠加侧风'
        parts.append(f"""<article><header><h2>{title}　<small>({wind:g}, 1)</small></h2><strong>{'通过' if metric['passed'] else '未通过'}</strong></header>
        <div class="kpi"><div>低空峰区投影<b>{number(metric['peak_error'])}</b></div><div>复检三维误差<b>{number(metric['error'])}</b></div><div>返航水平误差<b>{number(checks['home'])}</b></div></div>
        <p>{metric['samples']} 次采样 · {checks['frames']} 个关键帧 · {checks['risers']['matched']} 根立管匹配</p>
        <nav><a href="{name}/Review.html">查看示踪与复检</a><a href="{name}/Station.html">三维重建</a><a href="{name}/DigitalTwin.blend">Blender</a></nav>""")
        for key,title in [('sensitivity','调试工况 · 0.45 m 网格'),('holdout','扩展工况 · 0.375 m 网格')]:
            if not (folder/(key+'.csv')).exists():continue
            rows=list(csv.DictReader((folder/(key+'.csv')).open()))
            def count(k):return sum(int(a[k]) for a in rows)
            winds=sorted({float(a['wind_x']) for a in rows})
            heights=sorted({float(a['source_z']) for a in rows})
            parts.append(f'<h3>{title}</h3><p>原规则触发 {count("base_trigger")} 组，扩展规则触发 {count("triggered")} 组。半米内 {count("within_50cm")}/{len(rows)}，纯噪声报警 {count("control_alarm")} 组。</p>')
            parts.append('<table><tr><th>高度 ↓ / 横向来流 →</th>'+''.join(f'<th>{w:g}</th>' for w in winds)+'</tr>')
            for z in heights:
                parts.append(f'<tr><th>{z:.3f} m</th>')
                for w in winds:
                    a=next(a for a in rows if float(a['wind_x'])==w and float(a['source_z'])==z)
                    msg=f"{float(a['error_m']):.3f}" if a['error_m'] else ('未确认' if int(a['triggered']) else '未触发')
                    style='ok' if int(a['within_50cm']) else 'miss'
                    parts.append(f'<td class="{style}">{msg}</td>')
                parts.append('</tr>')
            parts.append(f'</table><a class="link" href="{name}/{key}.csv">下载逐项数据</a>')
        parts.append('</article>')
    html="""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>立管复检实验</title>
<style>*{box-sizing:border-box}body{background:#f0f4f7;color:#17334b;font:15px/1.7 "Microsoft Yahei",sans-serif;margin:25px auto;padding:0 22px;max-width:1340px}main{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,540px),1fr));gap:20px}
article{background:white;border-radius:12px;padding:22px;overflow:auto}header,.kpi,nav{display:flex;justify-content:space-between;align-items:center;gap:9px;flex-wrap:wrap}
.kpi{border-block:1px solid #e1ebf1;padding:14px 0;color:#47627b;font-size:13px}b{display:block;font-size:23px;color:#143e56}strong{color:#08755c}h1,h2,h3{margin:3px 0 12px}h3{margin-top:20px;font-size:17px}p{font-size:14px;color:#49667b}small{letter-spacing:1px;color:#5b7181}a{color:white;background:#155573;border-radius:6px;text-decoration:none;padding:6px 12px}a.link{color:#166282;background:none;padding:0;font-size:13px}nav{justify-content:start}table{width:100%;font-size:13px;text-align:center}td,th{padding:6px}th{background:#f0f5f8;font-weight:normal}td.ok{color:#126657;background:#d9f4eb}td.miss{color:#a64523;background:#fff0dd}</style>
<small>SUNRAY 150　/　PX4 SITL　·　单栋住宅</small><h1>立管泄漏源复检实验</h1>
<p>上方指标来自独立的闭环仿真飞行。下方矩阵复用各自航迹和原触发窗口，模拟不同源高度和横向来流。数值为三维误差，单位为米。未触发只表示该时间窗口内条件不足。两个矩阵使用相同建筑和立管，不代表独立飞行成功率。</p><main>"""
    (base/'Index.html').write_text(html+''.join(parts)+'</main><p>虚拟传感器使用无量纲被动示踪信号。仅用于算法评估，尚未验证真实气体和硬件。</p></html>')
if __name__=='__main__':
    root=Path(sys.argv[1]);write(root,[root]+[p for p in sorted(root.iterdir()) if (p/'verification.json').is_file()])
