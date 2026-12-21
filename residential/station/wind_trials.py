"""Paired synthetic sensitivity checks on logged paths. Does not change recorded alerts."""
from features import gas_experiment
from pathlib import Path
from scipy.spatial.transform import Rotation
import numpy as np
import json,csv,sys
def experiment(d):
    events=json.loads((d/'events.json').read_text())
    with (d/'flight.csv').open() as f:rows=list(csv.DictReader(f))
    trials=[]
    for side,yaw in [('west',0),('north',90),('east',180)]:
        obs=[v for _,name,v,_ in events if name=='advance' and v['side']==side]
        section=dict(axis='y',a=[np.median([v['x'] for v in obs]),min(v['lo'] for v in obs),np.median([v['z'] for v in obs])],b=[0,max(v['hi'] for v in obs),0])
        R=Rotation.from_euler('z',yaw,degrees=True)
        trace=[[float(r['t']),*R.apply([float(r[k]) for k in 'xyz'])] for r in rows if r['label']==side+'_scan']
        for seed in range(25,31):
            for clean in [True,False]:
                for sigma in [.035,.002]:
                    result=gas_experiment([section],trace,d,clean=clean,seed=seed,wind_std=sigma,save=False)
                    trials.append(dict(side=side,seed=seed,clean=clean,sigma=sigma,found=len(result['points']),error=result['errors']))
    (d/'paired.json').write_text(json.dumps(trials,indent=1))
    for sigma in [.035,.002]:
        records=[r for r in trials if r['sigma']==sigma]
        ok=[r for r in records if not r['clean'] and r['found']==3]
        errs=[e for r in ok for e in r['error']]
        print(sigma,len(ok),sum(r['found'] for r in records if r['clean']),np.mean(errs),np.max(errs))
if __name__=='__main__':experiment(Path(sys.argv[1]))
