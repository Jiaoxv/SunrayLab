"""Independent evaluation of the simulated crossing and repeat visits."""
from pathlib import Path
import sys,json
import numpy as np
from verify_mission import review

def crossing(folder):
    ref=np.loadtxt(folder/'reference.csv',delimiter=',',skiprows=1)
    panel=np.loadtxt(folder/'crossing.csv',delimiter=',',skiprows=1)
    tr=ref[(ref[:,0]>=panel[0,0])&(ref[:,0]<=panel[-1,0])]
    center=np.stack([np.interp(tr[:,0],panel[:,0],v) for v in panel[:,1:4].T],1)
    extent=np.array([.525,.225,1.85])
    dist=np.linalg.norm(np.maximum(abs(tr[:,1:4]-center)-extent,0),axis=1)
    events=json.loads((folder/'events.json').read_text())
    brake=next(e[0] for e in events if e[1]=='brake' and e[2]=='west_scan')
    resume=next(e[0] for e in events if e[1]=='resume' and e[0]>brake)
    return dict(brake_s=brake,resume_s=resume,duration_s=resume-brake,
                min_center_distance_m=float(dist.min()),closest_s=float(tr[dist.argmin(),0]),
                past_obstacle=bool(tr[-1,2]>center[-1,1]+extent[1]))

def verify(folder,dest):
    rep=review(folder,dest)
    rep['crossing']=crossing(folder)
    log=np.loadtxt(folder/'fusion.csv',delimiter=',',skiprows=1)
    rep['relocalization_updates']=int(log[-1,-1])
    rows=rep['visit_checks']
    rep['within_30cm']=sum(int(r['along_reference_to_target_m']<.30) for r in rows)
    rep['max_reference_review_m']=max(r['along_reference_to_target_m'] for r in rows)
    rep['max_estimated_review_m']=max(r['along_estimated_m'] for r in rows)
    (dest/'patrol.json').write_text(json.dumps(rep,indent=2))
    return rep
if __name__=='__main__':
    m=verify(Path(sys.argv[1]),Path(sys.argv[2]))
    print({k:m[k] for k in ['integrated','crossing','rmse_m','p95_m','peak_m','within_30cm','max_reference_review_m','home_xy_m','relocalization_updates']})
