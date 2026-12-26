"""Postflight-only review check. Never imported by the controller."""
from pathlib import Path
import numpy as np
import json,csv,sys
from adaptive_audit import audit

def review(folder,dest):
    rep=audit(folder)
    alerts=json.loads((folder/'alerts.json').read_text())
    events=json.loads((folder/'events.json').read_text())
    ref=np.loadtxt(folder/'reference.csv',delimiter=',',skiprows=1)
    rows=[]
    for item in alerts:
        side=item['side']
        record=json.loads((folder/side/'gas.json').read_text())
        along=0 if side=='north' else 1
        sign=-1 if side=='east' else 1
        arrivals=[e for e in events if e[1]=='arrive' and str(e[2]).startswith('review_'+side+'_')]
        for idx,(event,point) in enumerate(zip(arrivals,reversed(item['points']))):
            t,_,label,est=event
            pos=np.array([np.interp(t,ref[:,0],a) for a in ref[:,1:4].T])
            # Synthetic source labels are defined on the estimated local header.
            source=sign*record['expected_y'][-1-idx] if record['errors'] is not None else None
            rows.append(dict(side=side,visit=label,t=t,along_estimated_m=abs(est[along]-point[along]),
                along_reference_to_target_m=abs(pos[along]-point[along]),
                horizontal_standoff_m=abs(pos[1-along]-point[1-along]),
                height_difference_m=pos[2]-point[2],
                along_reference_to_injected_m=abs(pos[along]-source) if source is not None else None))
    dest.mkdir(exist_ok=True,parents=True)
    if rows:
        with (dest/'visits.csv').open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    rep['visit_checks']=rows
    rep['integrated']=rep['integrated'] and len(rows)==rep['reviewed'] and {x['side'] for x in alerts}=={'west','east','north'}
    (dest/'verification.json').write_text(json.dumps(rep,indent=2))
    return rep

if __name__=='__main__':
    rep=review(Path(sys.argv[1]),Path(sys.argv[2]))
    print('integrated',rep['integrated'],'reviews',rep['reviewed'],'rmse',rep['rmse_m'],'home',rep['home_xy_m'])
    if not rep['integrated']:raise SystemExit(1)
