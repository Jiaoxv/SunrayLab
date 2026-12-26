"""Paired blind synthetic gas localization tests using logged sampling trajectories."""
from pathlib import Path
import sys,json
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from gas import evaluate
from scene import Scene
from gust import simulate,invert

def benchmark(folder,dest,reps=8):
    rows=[]
    for i,side in enumerate(('west','north','east')):
        a=np.loadtxt(folder/side/'measurements.csv',delimiter=',',skiprows=1)
        t=a[:,0];p=a[:,1:4]
        # Use only measured header geometry and sensor trajectory.
        adv=[e[2] for e in json.loads((folder/'events.json').read_text()) if e[1]=='advance' and e[2]['side']==side]
        x,z=[float(np.median([r[key] for r in adv])) for key in ('x','z')]
        lo=max(min(r['lo'] for r in adv),p[:,1].min())
        hi=min(max(r['hi'] for r in adv),p[:,1].max())
        scene=Scene(dict(pipe=[[x,lo],[x,hi]],pipe_radius=z,obstacle_count=0,pillar_radius=.2,pillar_height=4,
            lateral=0,wind_xy=[-.52,0.],background=.04,sigma=.012,tau=.32,reflection=0,wall_y=-10))
        for count in range(4):
            for rep in range(reps):
                seed=90001+1000*i+100*count+rep
                rng=np.random.default_rng(seed)
                for _ in range(500):
                    truth=np.sort(rng.uniform(.55,scene.length-.55,count))
                    if count<2 or min(np.diff(truth))>.65:break
                w,y,rx,params=simulate(scene,t,p,truth,rng)
                row=dict(side=side,seed=seed,truth=truth.tolist(),**params)
                for key,flag in [('raw',False),('corrected',True)]:
                    fit=invert(scene,t,p,w,y,rx,flag)
                    row[key]=dict(**evaluate(scene,fit,truth,.25),positions=fit['arcs_m'])
                rows.append(row)
    summary={}
    for key in ('raw','corrected'):
        samples=[r[key] for r in rows]
        tp,fp,fn=[sum(r[k] for r in samples) for k in ('tp','fp','fn')]
        err=[e for r in samples for e in r['errors_m']]
        summary[key]=dict(tp=tp,fp=fp,fn=fn,precision=tp/max(tp+fp,1),recall=tp/max(tp+fn,1),
            clean_fp=sum(r['fp'] for r in samples if not r['truth']),
            mae_m=float(np.mean(err)) if err else None,
            exact=sum(r['fp']==r['fn']==0 for r in samples))
    dest.write_text(json.dumps(dict(run=folder.name,summary=summary,rows=rows),indent=1))
    print(len(rows),summary)
if __name__=='__main__':benchmark(Path(sys.argv[1]),Path(sys.argv[2]))
