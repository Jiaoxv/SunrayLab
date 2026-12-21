"""Offline observability test only. No ROS control. No leak coordinates are used to choose samples."""
from stress import s,ids,estimate,table,dump,root,evaluate
from gas import simulate
from multiprocessing import Pool
import csv,json,numpy as np
from copy import copy

def sample_path(scene,measured_wind):
    # Shift a scan downwind on each of two traversals of the entire known pipe.
    # This is a sensor sampling design, without obstacle or dynamics constraints.
    unit=measured_wind/np.linalg.norm(measured_wind)
    path=scene.at(np.linspace(0,scene.length,200))
    positions=np.vstack((path+.55*unit,path[::-1]+.85*unit))
    return np.c_[positions,np.r_[np.full(len(path),.5),np.full(len(path),.68)]]

def experiment(row):
    n=int(row['count']);seed=int(row['seed'])
    rng=np.random.default_rng(seed)
    arcs=sorted(rng.uniform(.05,s.length-.05,n))
    while n>1 and min(np.diff(arcs))<.45:arcs=sorted(rng.uniform(.05,s.length-.05,n))
    if 'truth' in row:assert np.allclose(json.loads(row['truth']),arcs)
    actual=copy(s)
    w=np.array(s.c['wind_xy'])+rng.uniform(-.045,.045,2)
    actual.c=dict(s.c,wind_xy=w,tau=rng.uniform(.2,.46))
    delay=rng.uniform(.02,.12)
    rng=np.random.default_rng(50000+seed)
    wind=w+rng.normal(0,.004,2)
    pos=sample_path(s,wind)
    times=np.arange(len(pos))*.1
    values=simulate(actual,times,pos,rng,arcs,[1.6,1.3,1.7][:n])
    mask=rng.random(len(pos))>.06
    probes=np.stack([np.interp(times+delay-.04,times,v) for v in pos.T],1)
    probes[:,:2]+=np.linspace(0,1,len(times))[:,None]*rng.normal(0,.025,2)
    fit=estimate(s,times[mask],probes[mask],values[mask],ids,np.tile(wind,(int(mask.sum()),1)),resolve_peaks=True)
    score=evaluate(s,fit,arcs)
    return [seed,n,arcs,fit['arcs_m'],score['tp'],score['fp'],score['fn'],sum(score['errors_m'])]
if __name__=='__main__':
    with (root/'paired.csv').open() as f:cases=[r for r in csv.DictReader(f) if r['condition']=='random']
    import sys
    label='resolved'
    if 'test' in sys.argv:
        label='heldout';cases=[dict(count=n,seed=k) for n in range(4) for k in range(2100,2124)]
    with Pool(4) as pool:rows=pool.map(experiment,cases)
    table(root/(label+'.csv'),'seed,count,truth,estimates,tp,fp,fn,abs_err',rows)
    tp,fp,fn,err=np.array([r[4:] for r in rows]).sum(0)
    stats=dict(trials=len(rows),tp=tp,fp=fp,fn=fn,recall=tp/(tp+fn),mae=err/tp)
    print(stats);dump(root/(label+'.json'),stats)


