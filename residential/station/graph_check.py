"""Score both full trajectories against the same reference after flight."""
from pathlib import Path
import numpy as np,json,sys

def assess(folder,dest):
    r=np.loadtxt(folder/'reference.csv',delimiter=',',skiprows=1)
    raw=np.loadtxt(folder/'fusion.csv',delimiter=',',skiprows=1)[:,:4]
    new=np.loadtxt(dest/'trajectory.csv',delimiter=',',skiprows=1)
    if not np.array_equal(raw[:,0],new[:,0]):raise ValueError('time mismatch')
    valid=(raw[:,0]>=r[0,0])&(raw[:,0]<=r[-1,0])
    t=raw[valid,0]
    gt=np.stack([np.interp(t,r[:,0],a) for a in r[:,1:4].T],axis=1)
    result=dict(run=folder.name,samples=len(t))
    errors=[]
    for key,arr in [('online',raw),('graph',new)]:
        pos=arr[valid,1:]
        err=np.linalg.norm((pos-pos[0])-(gt-gt[0]),axis=1)
        errors.append(err)
        result[key]=dict(rmse=float(np.mean(err**2)**.5),peak=float(err.max()),p95=float(np.percentile(err,95)))
    np.savetxt(dest/'comparison.csv',np.column_stack([t,*errors]),delimiter=',',header='t,online,graph')
    (dest/'score.json').write_text(json.dumps(result,indent=2))
    return result
if __name__=='__main__':print(assess(*map(Path,sys.argv[1:])))
