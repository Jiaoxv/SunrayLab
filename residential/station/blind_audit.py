"""After disarm only. Compare SLAM, visit order and coverage with the held-out fixture."""
from pathlib import Path
from scipy.optimize import linear_sum_assignment
import sys,json,csv,shutil
import numpy as np
from score import assess
from network_audit import audit
from server import Feed
from blind_policy import world

def evaluate(d,target):
    code=int((d/'exit.txt').read_text())
    target.mkdir(parents=True,exist_ok=True)
    fixture=json.loads((d/'fixture.json').read_text())
    events=json.loads((d/'events.json').read_text()) if (d/'events.json').exists() else []
    ref=np.loadtxt(d/'reference.csv',delimiter=',',skiprows=1)
    for name in ('task.log','events.json','navigation.csv','fixture.json','reference.csv','fusion.csv','exit.txt'):
        if (d/name).exists():shutil.copyfile(d/name,target/name)
    data=dict(asset=fixture['asset'],seed=fixture['seed'],run=d.name,code=code,passed=False,
        max_range=float(np.linalg.norm(ref[:,1:3],axis=1).max()))
    if not events:
        (target/'check.json').write_text(json.dumps(data,indent=1))
        return data
    m=assess(d)
    def rows(k):return [a for a in events if a[1]==k]
    points=np.array([a[2]['point'] for a in rows('bend')]).reshape(-1,3)
    design=np.array([e['a'] for e in fixture['edges'] if e['id'].startswith('main')])-fixture['pad']
    cost=np.linalg.norm(points[:,None]-design,axis=2)
    i,j=linear_sum_assignment(cost)
    err=cost[i,j]
    joins=rows('joined')
    log=(d/'vehicle.log').read_text()
    landed=log.count('Disarmed by landing')==1 and 'DISARMED' in (d/'task.log').read_text()
    passed=bool(code==0 and landed and len(joins)==1 and len(points)==len(design)
        and m['home_xy_m']<.5 and m['max_pose_gap_s']<.4 and np.max(err)<.65)
    data.update(passed=passed,landed=landed,bends=len(points),corner_errors=err.tolist(),
        joins=len(joins),rmse=m['rmse_m'],peak=m['peak_m'],home=m['home_xy_m'],
        duration=m['duration_s'],max_gap=m['max_pose_gap_s'],frames=m['keyframes'],
        path=float(np.linalg.norm(np.diff(ref[:,1:4],axis=0),axis=1).sum()),
        find_yaw=rows('found')[0][2]['yaw'] if rows('found') else None,
        direction=rows('found')[0][2]['sign'] if rows('found') else None)
    if not code:
        from facade_check import support
        data['facade_cells']=support(d,fixture)
        coverage=audit(d,fixture)
        data['coverage']=coverage['groups']
        passed=passed and coverage['groups']['Header']['ratio']>=.95
        data['pipe_passed']=passed
        passed=passed and min(data['facade_cells'].values())>=40
        data['passed']=passed
        (target/'coverage.json').write_text(json.dumps(coverage,indent=1))
    (target/'check.json').write_text(json.dumps(data,indent=1))
    m['passed']=passed
    (d/'score.json').write_text(json.dumps(m,indent=1))
    if code:return data
    f=Feed(d)
    f.update()
    poly=[]
    for k,a in enumerate(rows('bend')):
        b=rows('bend')[(k+1)%len(points)]
        p1,p2=a[2]['point'],b[2]['point']
        axis='x' if abs(p2[0]-p1[0])>abs(p2[1]-p1[1]) else 'y'
        if k+1==len(points) and not joins:continue
        poly.append(dict(a=p1,b=p2,axis=axis,r=.06,t=b[0] if k+1<len(points) else joins[0][0]))
    from blind_risers import extract
    branches=extract(d,poly)
    true=np.array([e['b'] for e in fixture['edges'] if e['id'].startswith('rise')]).reshape(-1,3)-fixture['pad']
    detected=np.array([e['b'] for e in branches]).reshape(-1,3)
    cost=np.linalg.norm(detected[:,None]-true,axis=2)
    ii,jj=linear_sum_assignment(np.where(cost<.5,cost,1e5))
    errors=cost[ii,jj]
    data['risers']=dict(detected=len(branches),expected=len(true),matched=int((errors<.5).sum()),
        errors_m=errors[errors<.5].tolist())
    poly.extend(branches)
    (target/'check.json').write_text(json.dumps(data,indent=1))
    markers=[dict(t=t,label={'found':'识别主管','bend':'确认转角','seek_corner':'斜向复测','joined':'检测闭环','complete':'返回起点'}[tag])
             for t,tag,h,p in events if tag in ('found','bend','seek_corner','joined','complete')]
    if (d/'volume.npz').exists():
        labels={'anomaly':'触发异常复检','localized':'估算泄漏位置','uncertain':'复测未确认'}
        markers.extend(dict(t=t,label=labels[k]) for t,k,_,_ in events if k in labels)
        markers.sort(key=lambda a:a['t'])
        f.details.update(gases=[dict(t=t,points=[v['point']]) for t,k,v,_ in events if k=='localized'])
    tr=np.array([a['p'] for a in f.mapping.history])
    center=(tr.max(0)+tr.min(0))/2
    f.details.update(side='blind',segments=poly,points=[],success=passed,decisions=markers,
                     bounds=[*center[:2],float(max(19,np.ptp(tr[:,:2],axis=0).max()*1.56))])
    f.write_output(target)
    return data
if __name__=='__main__':print(evaluate(*map(Path,sys.argv[1:])))
