"""Single-step comparison with the same previous fused pose, scored offline."""
import sys,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from floor_guard import floor
from slam import floor_plane

def run(d):
    f=np.loadtxt(d/'fusion.csv',delimiter=',',skiprows=1)
    r=np.loadtxt(d/'reference.csv',delimiter=',',skiprows=1)
    tests=[]
    for path in sorted(d.glob('frame_*.npz')):
        t=int(path.stem[6:])*.001
        i=np.searchsorted(f[:,0],t-.001)
        if i<=0 or i>=len(f) or f[i-1,3]<2 or t-f[i-1,0]>.15:continue
        with np.load(path) as z:
            q=Rotation.from_quat(z['imu']).apply(z['scan'])
            prior=f[i-1,3]+z['velocity'][2]*(t-f[i-1,0])
        h=np.interp(t,r[:,0],r[:,3])
        tests.append([np.nan if a is None else abs(a[2]+h) for a in (floor_plane(q,prior),floor(q,prior))])
    a=np.array(tests)
    both=a[np.isfinite(a).all(axis=1)]
    return dict(run=d.name,count=len(a),shared=len(both),missing=np.isnan(a).sum(axis=0).tolist(),
        rms=np.sqrt(np.mean(both**2,axis=0)).tolist(),maximum=both.max(axis=0).tolist())
if __name__=='__main__':
    rows=[run(Path(v)) for v in sys.argv[2:]]
    print(rows)
    Path(sys.argv[1]).write_text(json.dumps(rows,indent=2))
