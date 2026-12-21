"""Independent single-sortie evaluation. Run only after the simulator exits."""
import sys,json,csv
from pathlib import Path
import numpy as np
from score import assess
def check(folder):
    rep=assess(folder)
    ref=np.loadtxt(folder/'reference.csv',delimiter=',',skiprows=1)
    tr=np.loadtxt(folder/'fusion.csv',delimiter=',',skiprows=1)
    log=(folder/'vehicle.log').read_text()
    task=json.loads((folder/'events.json').read_text())
    metrics=[]
    for t,event,label,p in task:
        if event!='arrive' and event!='turn':continue
        real=np.array([np.interp(t,ref[:,0],a) for a in ref[:,1:4].T])
        q=ref[np.argmin(abs(ref[:,0]-t)),4:8]
        x,y,z,w=q
        yaw=np.degrees(np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z)))
        metrics.append(dict(label=label,t=t,actual=real.tolist(),estimated=p,
                        yaw_deg=round(yaw,2),error=float(np.linalg.norm(real-p))))
    seq=[m['label'] for m in metrics]
    required=['west','nw','north','ne','east','east_return','ne_back','north_back','home','approach']
    rep.update(legs=metrics,armed=log.count('Armed by external command'),landings=log.count('Disarmed by landing'),
              turns=sum(e[1]=='turn' for e in task),actual_path_m=np.linalg.norm(np.diff(ref[:,1:4],axis=0),axis=1).sum())
    labels={str(g['label']):g['t'] for g in metrics}
    cruise=ref[(ref[:,0]>=labels.get('west_start',0))&(ref[:,0]<=labels.get('home',ref[-1,0]))]
    rep['cruise_min_height_m']=float(cruise[:,3].min()) if len(cruise) else 0.
    rep['side']='loop'
    rep['continuous']=bool(rep['passed'] and rep['cruise_min_height_m']>.5 and rep['armed']==rep['landings']==1 and rep['turns']==4 and
        [s for s in seq if s in required]==required and rep['home_xy_m']<.5 and rep['max_pose_gap_s']<.4)
    (folder/'audit-loop.json').write_text(json.dumps(rep,indent=2))
    return rep
if __name__=='__main__':
    rep=check(Path(sys.argv[1]));print({k:v for k,v in rep.items() if k!='legs'})
