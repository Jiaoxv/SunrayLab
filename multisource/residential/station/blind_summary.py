"""Collect independent audits. Do not blend development trials with the current fixtures."""
import csv,json,sys
from pathlib import Path
import numpy as np
from blind_report import report

def summarize(base,folders):
    report(base,folders)
    rows=[];single=[];paired=[];controls=[]
    for num,d in enumerate(folders,1):
        run=json.loads((d/'check.json').read_text())
        fixture=json.loads((d/'fixture.json').read_text())
        current=fixture.get('mesh')=='baked'
        r=run.get('risers',{})
        def metric(k):
            return round(run[k],3) if k in run else ''
        row={'序号':num,'场景':'转换网格' if current else '早期场景','住宅':run['asset'],'种子':run['seed'],
            '记录':run['run'],'通过':int(run['passed']),'降落上锁':int(run.get('landed',False)),
            '转角数':run.get('bends',0),'闭环数':run.get('joins',0),'定位RMSE(m)':metric('rmse'),
            '返航误差(m)':metric('home'),'最大转角误差(m)':round(max(run['corner_errors']),3) if run.get('corner_errors') else '',
            '最大记录间隔(s)':metric('max_gap'),'主管可见比例':run.get('coverage',{}).get('Header',{}).get('ratio',''),
            '匹配立管':r.get('matched',''),'检出立管':r.get('detected',''),'设计立管':sum(e['id'].startswith('rise') for e in fixture['edges'])}
        if current and (d/'tracer.json').is_file():
            tr=json.loads((d/'tracer.json').read_text())['runs']
            for key,values,tag in [('error',single,'单风向'),('paired_error',paired,'双风向')]:
                a=[t[key] for t in tr if t[key] is not None];values.extend(a)
                row[tag+'检出数']=len(a)
                row[tag+'平均误差(m)']=round(np.mean(a),3) if a else ''
            controls.extend([t['paired_false_positive'] for t in tr])
        rows.append(row)
    with (base/'Results.csv').open('w',newline='',encoding='utf-8-sig') as f:
        writer=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
        writer.writeheader();writer.writerows(rows)
    for row in rows:
        if row['场景']=='转换网格':print(row)
    for name,v in [('single',single),('paired',paired)]:
        if v:print(name,len(v),np.mean(v),np.max(v))
    print('paired controls',len(controls),'FP',sum(controls))
if __name__=='__main__':summarize(Path(sys.argv[1]),list(map(Path,sys.argv[2:])))
