"""West facade only. Concentration and anemometer observations are synthetic."""
import numpy as np
from gas import source, sensor, evaluate
from scene import Scene, dump
from joint_fit import estimate, changing_wind
from pathlib import Path

def domain(full=False):
    return Scene(dict(pipe=[[-.63,-6.3],[-.63,6.3 if full else -2]],pipe_radius=2.5,obstacle_count=0,
                      pillar_radius=.2,pillar_height=4,lateral=0,wind_xy=[-.52,0.],
                      background=.04,sigma=.007,tau=.32,reflection=0,wall_y=-10))

def sample(s,t,p,rng,arcs):
    w=np.array([[-.51,.026],[-.46,-.042],[-.54,.065]])[np.minimum(2,np.arange(len(t))*3//len(t))]
    measured=w+rng.normal(0,.002,w.shape)
    # Virtual probe is 0.25 m below the estimated vehicle position.
    raw=changing_wind(p,source(s,arcs),w,s.c)@np.array([1.6,1.25,1.45][:len(arcs)])
    y=.04+sensor(t,raw,.35)+rng.normal(0,s.c['sigma'],len(t))
    return measured,y

def inspect(trace,arcs=(.98,3.30),seed=9026,save=True,full=False):
    s=domain(full)
    a=np.array(trace)
    t=np.arange(a[0,0],a[-1,0],.10)
    p=np.stack([np.interp(t,a[:,0],r) for r in a[:,1:4].T],1)
    p[:,2]-=.25
    wind,y=sample(s,t,p,np.random.default_rng(seed),arcs)
    fit=estimate(s,t,p,y,[0],wind,resolve_peaks=full)
    # Never pass the labels to the review controller.
    points=s.at(fit['arcs_m'])[:,1].tolist()
    if save:
        np.savetxt('measurements.csv',np.c_[t,p,wind,y],delimiter=',',header='t,x,y,z,wx,wy,synthetic')
        dump('gas_report.json',dict(fit=fit,truth=arcs,score=evaluate(s,fit,arcs),review_y=points))
    return points,evaluate(s,fit,arcs)

if __name__=='__main__':
    import csv,sys
    with open(Path(sys.argv[1])/'flight.csv') as f:
        trace=[[float(v[k]) for k in ['t','x','y','z']] for v in csv.DictReader(f) if v['label'] in ('valve_B','valve_C','clear','around','resume')]
    for case in [[],[.98],[.98,3.3]]:print(inspect(trace,case,save=False))


