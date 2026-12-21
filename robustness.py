"""Repeat synthetic gas fits on fixed, first-pass-only Gazebo traces; no Gazebo reruns."""
import os,sys,csv,json,contextlib,io,platform
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['OMP_NUM_THREADS']='1'
base=Path(__file__).resolve().parent
sys.path.insert(0,str(base/'core'))
from scene import Scene,read
from bridge import records,supported
from gas import inverse,evaluate,simulate
import numpy as np,scipy
from joint_fit import estimate
new='--joint' in sys.argv
holdout='--holdout' in sys.argv
def run(root):
    c=read(base/'core/config/scene.json')
    with contextlib.redirect_stdout(io.StringIO()):s=Scene(c)
    data=[]
    for name in ('static','surprise'):
        d=root/name
        rows=[r for r in records(d/'measurements.csv') if r['phase']=='0']
        t=np.array([float(r['time']) for r in rows])
        p=np.array([[float(r[k]) for k in ('probe_x','probe_y','probe_z')] for r in rows])
        ids=supported(s,[r for r in records(d/'tracks.csv') if int(r['t_ns'])<=round((t[-1]+1)*1e9)])
        if len(ids)!=5:raise ValueError('incomplete observed segments')
        for mode in ('nominal','wind_lag','empty'):
            for i in range(20):
                seed=(912150 if holdout else 360150)+i
                rng=np.random.default_rng(seed)
                arcs=[] if mode=='empty' else [rng.uniform(.42,.95),rng.uniform(3.25,4.12)]
                if holdout and arcs:
                    count=1+i%3
                    while True:
                        arcs=sorted(rng.uniform(.1,s.length-.1,count).tolist())
                        if all(b-a>.45 for a,b in zip(arcs,arcs[1:])):break
                q=rng.uniform(1.05,1.75,len(arcs))
                actual=dict(c)
                if mode=='wind_lag':
                    actual.update(wind_xy=(np.array(c['wind_xy'])+rng.uniform(-.045,.045,2)).tolist(),tau=rng.uniform(.22,.47))
                with contextlib.redirect_stdout(io.StringIO()):gen=Scene(actual)
                y=simulate(gen,t,p,rng,arcs,q)
                f=(estimate if new else inverse)(s,t,p,y,ids)
                e=evaluate(s,f,arcs)
                data.append(dict(case=name,mode=mode,seed=seed,truth=arcs,strength=q.tolist(),wind=actual['wind_xy'],tau=actual['tau'],estimates=f['arcs_m'],tp=e['tp'],fp=e['fp'],fn=e['fn'],errors=e['errors_m']))
    return data
if __name__=='__main__':
    root=Path(sys.argv[1]) if len(sys.argv)>1 and not sys.argv[1].startswith('--') else base/'results/trial-SJmvN3qj'
    data=run(root);out={}
    for m in ('nominal','wind_lag','empty'):
        a=[r for r in data if r['mode']==m]
        out[m]=dict(runs=len(a),perfect=sum(r['fp']==r['fn']==0 for r in a),**{k:sum(r[k] for r in a) for k in ('tp','fp','fn')})
    print(out)
    (root/('gas_replay'+('_joint' if new else '')+('_holdout' if holdout else '')+'.json')).write_text(json.dumps(dict(python=platform.python_version(),numpy=np.__version__,scipy=scipy.__version__,summary=out,cases=data),indent=2),encoding='utf8')
