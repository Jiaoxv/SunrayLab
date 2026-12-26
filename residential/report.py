"""Build the team guide from completed, audited experiment records."""
import json,sys
from pathlib import Path
def percent(v):return f'{v*100:.2f}'
runs=[Path(p) for p in sys.argv[1:]]
table=['|场景 / 目录|时间 s|三维 RMSE|P95|最大误差|柱净距|气源匹配|回访|降落水平偏差|',
       '|---|---:|---:|---:|---:|---:|---:|---:|---:|']
notes=[]
for i,d in enumerate(runs):
    a=json.loads((d/'audit.json').read_text())
    if not a['passed']:raise RuntimeError(d)
    n=a['sources']
    case='无源对照' if not n else ('三立管' if n==2 else ('六立管复跑' if not i else '六立管首轮'))
    gap=percent(a['post_margin']) if a['post_margin'] is not None else '—'
    score=str(a['tp'])+'/'+str(n) if n else '0 误报'
    timing=f"{a['interval_s']:.2f} / {a['duration']:.2f}"
    table.append('|'+ '|'.join([case+' '+d.name,timing,percent(a['rmse']),percent(a['p95']),percent(a['max_error']),gap,score,str(a['reviews']),percent(a['home_offset'])])+'|')
    notes.append(f"- {d.name} 的雷达与深度有效更新分别为 {a['lidar']} 和 {a['depth']} 次。收到 {a['splines']} 条 B 样条记录，在 {a['flight_rows']} 行中有 {a['ego_applied']} 行采用曲线建议。"+('日志中出现 EGO 紧停。' if a['ego_stop'] else '未记录 EGO 紧停。'))
    if not i:
        error='、'.join(percent(v) for v in a['errors'])
        summary=f"六立管复跑的三处弧长误差为 {error} cm。添加施工柱的服务返回后 {a['replan_s']*1000:.0f} ms 记录了绕行计划。最高飞行高度 {a['peak_z']:.2f} m。最终真值高度 {a['final_xyz'][2]:.3f} m，已自动上锁。"
text='以下距离和误差单位为厘米，时间列按巡检时段 / 记录时段列出。\n\n'+'\n'.join(table)+'\n\n'+summary+'\n\n'+'\n'.join(notes)
guide=Path('guide.md').read_text(encoding='utf8').replace('REPORT_ROWS',text).replace('ANIM_ID',runs[0].name)
Path('README.md').write_text(guide,encoding='utf8')


