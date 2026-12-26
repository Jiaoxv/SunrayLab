from pathlib import Path
from scipy.optimize import linear_sum_assignment
import numpy as np,json,sys,shutil
from blind_audit import evaluate
from blind_report import report
from blind_policy import world


def review_metrics(events,sources):
    found=next((e for e in events if e[1]=='found'),None)
    points=[]
    reviews=[]
    alarms=0
    for e in events:
        if e[1]!='anomaly':continue
        t,k,v,p=e
        prior=[x for x in events if x[1]=='sense' and x[0]<=t]
        end=next((x[0] for x in events if x[0]>=t and x[1]=='arrive' and x[2]=='free_tracer_resume'),None)
        outcome=next((x[1] for x in events if x[0]>=t and (end is None or x[0]<=end) and x[1] in ('localized','uncertain')),None)
        reviews.append(dict(start=t,end=end,duration_s=end-t if end is not None else None,outcome=outcome))
        # A re-inspection that concludes "uncertain" (no clean source profile) is
        # a correct negative finding, not a reported source, so it is not an alarm.
        if outcome!='localized':continue
        alarms+=1
        if found and prior:
            h=prior[-1][2]
            points.append(world(h['yaw'],found[2]['sign'],h['x'],v['u'],h['z']))
    ap=np.asarray(points).reshape(-1,3)
    costs=np.linalg.norm(sources[:,None,:2]-ap[None,:,:2],axis=2)
    i,j=linear_sum_assignment(np.where(costs<.5,costs,1e5))
    matched=int((costs[i,j]<.5).sum())
    durations=[r['duration_s'] for r in reviews if r['duration_s'] is not None]
    return dict(review_matches=matched,false_alarms=alarms-matched,reviews=reviews,
        review_durations_s=durations,review_mean_s=float(np.mean(durations)) if durations else None,
        review_max_s=max(durations) if durations else None)


def audit(d,target):
    result=evaluate(d,target)
    report(target,[target])
    events=json.loads((d/'events.json').read_text())
    loc=[v['point'] for t,k,v,p in events if k=='localized']
    alerts=[v for t,k,v,p in events if k=='anomaly']
    with np.load(d/'volume.npz') as f:
        src=f['sources'];wind=f['wind']
    costs=np.linalg.norm(src[:,None]-np.asarray(loc).reshape(1,-1,3),axis=2)
    i,j=linear_sum_assignment(np.where(costs<.5,costs,1e5))
    errors=costs[i,j];n=int((errors<.5).sum())
    resume=sum(k=='localized' for t,k,v,p in events)
    metrics=review_metrics(events,src)
    info=dict(run=d.name,patrol=result['passed'],expected=len(src),found=len(loc),matches=n,errors=errors.tolist(),
        missed=len(src)-n,false_positives=len(loc)-n,
        points=loc,sources=src.tolist(),wind=wind.tolist(),alerts=alerts,resumed=resume,
        **metrics)
    info['passed']=bool(result['passed'] and n==len(src) and len(loc)==n
        and not info['false_positives'] and not info['false_alarms'])
    for f in ['instrument.csv','volume.npz']:shutil.copyfile(d/f,target/f)
    (target/'multi.json').write_text(json.dumps(info,indent=1))
    print(info)
if __name__=='__main__':audit(*map(Path,sys.argv[1:]))
