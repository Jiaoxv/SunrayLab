from pathlib import Path
from scipy.optimize import linear_sum_assignment
import numpy as np,json,sys,shutil
from blind_audit import evaluate
from blind_report import report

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
    resume=sum(k=='arrive' and v=='free_tracer_resume' for t,k,v,p in events)
    info=dict(run=d.name,patrol=result['passed'],expected=len(src),found=len(loc),matches=n,errors=errors.tolist(),
        points=loc,sources=src.tolist(),wind=wind.tolist(),alerts=alerts,resumed=resume,
        passed=bool(result['passed'] and n==len(src)==len(loc)==resume))
    for f in ['instrument.csv','volume.npz']:shutil.copyfile(d/f,target/f)
    (target/'multi.json').write_text(json.dumps(info,indent=1))
    print(info)
if __name__=='__main__':audit(*map(Path,sys.argv[1:]))
