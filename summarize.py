"""Generate offline figures and observed cylinder endpoints for the team."""
import json,sys,csv
from pathlib import Path
def read(p):return json.loads(p.read_text())
fixed,random=map(Path,sys.argv[1:3])
for run in map(Path,sys.argv[3:]):
    with (run/'tracks.csv').open() as f,(run/'axes.csv').open('w',newline='') as out:
        w=csv.writer(out)
        w.writerow('t_ns,id,x0,y0,z0,x1,y1,z1,r_m'.split(','))
        for v in csv.DictReader(f):
            if v['observed']!='1':continue
            ends=[float(v[k])+sign*.5*float(v['length_m'])*float(v['u'+k]) for sign in (-1,1) for k in 'xyz']
            w.writerow([v['t_ns'],v['id'],*ends,v['r_m']])
html="""<meta charset=utf-8><title>定位与感知实验</title>
<style>body{background:#edf2f3;color:#183a48;font:16px Microsoft Yahei,sans-serif;max-width:1080px;margin:36px auto}section{background:white;padding:24px 30px;border-radius:14px;margin:16px 0}h1{font-size:28px}h2{font-size:19px;margin:0 0 12px}small,p{color:#486673}div{display:grid;grid-template-columns:150px auto 100px;align-items:center;gap:24px;margin:11px 0}span{background:#eff4f5;border-radius:4px;overflow:hidden}i{display:block;height:16px}b{text-align:right}table{width:100%;text-align:left;line-height:2}td{border-top:1px solid #dde6e8}</style>
<small>SUNRAY 150　 /　 OFFLINE VALIDATION</small><h1>合成气体定位与点云回放</h1><p>使用动态整机初巡轨迹。每档 12 组，弧长误差不超过 0.25 米算作匹配。两套试验共用无源对照。</p>
<section><h2>不同源位下的召回率</h2>"""
def bar(name,r,color):
    return f'<div>{name}<span><i style="background:{color};width:{100*r}%"></i></span><b>{r:.1%}</b></div>'
groups=[read(p/'metrics.json') for p in (fixed,random)]
for n in range(1,4):
    for res,label,color in zip(groups,['固定','随机'],['#208776','#da8540']):
        html+=bar(str(n)+' 源 · '+label,res[n]['recall'],color)
html+='</section><section><h2>随机源位的匹配结果</h2><table><tr><th>源数<th>匹配<th>误报<th>漏报<th>有误报的组占比<th>匹配平均误差'
for r in groups[1]:
    err='—' if r['mae'] is None else '%.2f cm'%(100*r['mae'])
    html+='<tr><td>%(n)d<td>%(tp)d<td>%(fp)d<td>%(fn)d<td>%(percent).1f%%<td>%(err)s'%dict(r,percent=r['fp_trial_rate']*100,err=err)
html+='</table></section><section><h2>PCL 跟踪有观测的帧占比</h2>'
with (fixed/'pcl.csv').open() as f:rows=list(csv.DictReader(f))
for key,label in [('flight','原始回放'),('flight_drop_noise_drift','丢帧、噪声及漂移'),('flight_occluded','局部遮挡')]:
    group=[v for v in rows if v['scene']==key]
    html+=bar(label,sum(int(v['observed_frames']) for v in group)/sum(int(v['frames']) for v in group),'#39779e')
html+='</section><p>点云指标按输入的累积窗口统计。遮挡条件下有一段管道失去支持。以上结果仅用于仿真对比。</p>'
Path('Statistics.html').write_text(html,encoding='utf8')

