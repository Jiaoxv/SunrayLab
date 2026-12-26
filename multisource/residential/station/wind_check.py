"""Re-estimate frozen concentration samples; never supply injected positions to the fit."""
import sys,json
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from joint_fit import estimate
from scene import Scene
def infer(data,geometry,wind_std):
    t,x,y,z,wx,wy,c=data.T
    # Use sensor span and observed header plane, without any source position labels.
    X,H=geometry
    lo=y.min();hi=y.max()
    s=Scene(dict(pipe=[[X,lo],[X,hi]],pipe_radius=H,obstacle_count=0,pillar_radius=.2,pillar_height=4,lateral=0,
                 wind_xy=[-.52,0.],background=.04,sigma=.007,tau=.32,reflection=0,wall_y=-10))
    fit=estimate(s,t,np.c_[x,y,z],c,[0],np.c_[wx,wy],resolve_peaks=True,wind_std=wind_std)
    return sorted([v+lo for v in fit['arcs_m']])
def compare(folder):
    out=[]
    events=json.loads((folder/'events.json').read_text())
    for name in ['west','north','east']:
        adv=[d for _,tag,d,_ in events if tag=='advance' and d['side']==name]
        geom=[np.median([d[key] for d in adv]) for key in ('x','z')]
        data=np.loadtxt(folder/name/'measurements.csv',delimiter=',')
        for sigma in [.035,.002]:
            pred=infer(data,geom,sigma)
            truth=json.loads((folder/name/'gas.json').read_text())['expected_y']
            error=np.abs(np.subtract(pred,truth)).tolist() if len(truth)==len(pred) else None
            out.append(dict(side=name,wind_std=sigma,estimated=pred,absolute_errors_m=error))
    return out
if __name__=='__main__':
    for f in sys.argv[1:]:
        folder=Path(f);out=compare(folder)
        (folder/'wind_comparison.json').write_text(json.dumps(out,indent=2))
        for row in out:print(row['side'],row['wind_std'],row['absolute_errors_m'])
