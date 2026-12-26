"""Paired replay of the earlier ground-pipe tests. No simulator control."""
from scene import Scene,read,table,dump,Path
from gas import plume,source,sensor,evaluate,simulate
from joint_fit import estimate
from copy import copy
from multiprocessing import Pool
import csv, numpy as np

root=Path(__file__).resolve().parent/'benchmark'
s=Scene(read(root/'scene.json'))
traj=np.loadtxt(root/'flight.csv',delimiter=',')
a=traj[traj[:,7]==0]
t=a[:,0];p=a[:,1:4]+s.c['gas_offset_body_m']
ids=read(root/'report.json')['segments']

def test(pair):
    condition,n,k=pair
    rng=np.random.default_rng(k)
    if condition=='gust':
        arcs=[.62,3.62]
        winds=np.array(s.c['wind_xy'])+rng.uniform([-.09,-.16],[.09,.16],(3,2))
        raw=np.zeros(len(t));obs=np.zeros((len(t),2))
        for w,idx in zip(winds,np.array_split(np.arange(len(t)),3)):
            raw[idx]=plume(p[idx],source(s,arcs),dict(s.c,wind_xy=w))@s.c['strength']
            obs[idx]=w
        y=np.maximum(0,s.c['background']+sensor(t,raw,rng.uniform(.22,.42))+rng.normal(0,s.c['sigma'],len(t)))
        times=t;probes=p
    else:
        arcs=sorted(rng.uniform(.05,s.length-.05,n))
        while n>1 and min(np.diff(arcs))<.45:arcs=sorted(rng.uniform(.05,s.length-.05,n))
        w=np.array(s.c['wind_xy'])+rng.uniform(-.045,.045,2)
        tau=rng.uniform(.2,.46)
        delay=rng.uniform(.02,.12)
        actual=copy(s);actual.c=dict(s.c,wind_xy=w,tau=tau)
        y=simulate(actual,t,p,rng,arcs,[1.6,1.3,1.7][:n])
        mask=rng.random(len(t))>.06
        probes=np.stack([np.interp(t+delay-.04,t,x) for x in p.T],1)
        probes[:,:2]+=np.linspace(0,1,len(t))[:,None]*rng.normal(0,.025,2)
        times=t[mask];probes=probes[mask];y=y[mask];obs=np.tile(w,(len(y),1))
    # Both methods see the same concentration. Only the second receives wind data.
    measured=obs+rng.normal(0,.004,obs.shape)
    errors=[]
    for model in (None,measured):
        fit=estimate(s,times,probes,y,ids,model)
        score=evaluate(s,fit,arcs)
        errors.extend([score['tp'],score['fp'],score['fn'],sum(score['errors_m']),fit['arcs_m']])
    return [condition,k,n,arcs,*errors]

if __name__=='__main__':
    cases=[('gust',2,3100+i) for i in range(12)]+[('random',n,2000+i) for n in range(4) for i in range(12)]
    with Pool(4) as pool:rows=pool.map(test,cases)
    table(root/'paired.csv','condition,seed,count,truth,tp0,fp0,fn0,abs_err0,fit0,tp1,fp1,fn1,abs_err1,fit1',rows)
    stats={}
    for name in ('gust','random'):
        for i in (0,1):
            x=np.array([r[4+5*i:8+5*i] for r in rows if r[0]==name])
            tp,fp,fn,err=x.sum(0)
            stats[name+str(i)]=dict(trials=len(x),tp=tp,fp=fp,fn=fn,recall=tp/(tp+fn),precision=tp/(tp+fp),mae=err/tp)
    dump(root/'paired.json',stats);print(stats)


