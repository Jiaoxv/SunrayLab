"""Aggregate observed PCL cylinders. Only measured intervals are kept."""
import csv,sys,os,json
from pathlib import Path
import numpy as np
def features(path,until=np.inf):
    if not path.is_file():return []
    groups=[]
    with path.open() as fd:
        for row in csv.DictReader(fd):
            if row.get('observed')!='1':continue
            try:
                t=float(row['t_ns'])*1e-9
                x,y,z,ux,uy,uz,r,l=[float(row[k]) for k in 'x y z ux uy uz r_m length_m'.split()]
            except (TypeError,KeyError,ValueError):continue
            if t>until or not .036<=r<=.09 or l<.34:continue
            if abs(uz)>.97:axis='z';a,b=y,z
            elif abs(uy)>.97:axis='y';a,b=z,y
            else:continue
            track=next((g for g in groups if g[0]==axis and abs(g[1]-a)<.14 and abs(g[2]-x)<.15),None)
            if track is None:
                track=[axis,a,x,[]];groups.append(track)
            track[3].append([t,x,a,b-l/2,b+l/2,r])
    result=[]
    for axis,_,_,items in groups:
        times,x,a,low,high,r=np.asarray(items).T
        if len(set(times))<4:continue
        x,a,r=map(float,map(np.median,(x,a,r)))
        # Require support from more than one timestamp for each 5 cm bin.
        grid=np.arange(min(low),max(high),.05)
        stamps=[sorted(set(times[(low<=v)&(high>=v)])) for v in grid]
        h=np.array(list(map(len,stamps)))
        indexes=np.where(h>=2)[0]
        for bins in np.split(indexes,np.where(np.diff(indexes)>2)[0]+1):
            if len(bins)<8:continue
            lo,hi=grid[bins[0]],grid[bins[-1]]
            def point(v):return np.round([x,a,v] if axis=='z' else [x,v,a],3).tolist()
            result.append(dict(axis=axis,a=point(lo),b=point(hi),r=round(r,4),hits=len(set(times)),t=float(sorted(set(times))[3]),
                 observed=[[round(float(grid[i]-lo),3),round(float(stamps[i][1]),3)] for i in bins]))
    main=header(result)
    if main and main['b'][1]-main['a'][1]>2:
        # Reject isolated parallel rails away from the measured header plane.
        result=[g for g in result if abs(g['a'][0]-main['a'][0])<.17]
    return result

def header(lines):
    choices=[g for g in lines if g['axis']=='y']
    return max(choices,key=lambda g:g['b'][1]-g['a'][1],default=None)

def gas_experiment(lines,trace,folder,clean=False,seed=9026,save=True,wind_std=.035,gusts=False):
    """Synthetic plume sampled along an estimated path, constrained by the measured header."""
    sys.path.insert(0,os.environ.get('GAS_LIB',str(Path(__file__).resolve().parent.parent)))
    from scene import Scene
    from joint_fit import estimate,changing_wind
    from gas import source,sensor
    line=header(lines)
    if not line:return None
    x,lo,z=line['a'];hi=line['b'][1]
    tr=np.array(trace)
    if len(tr)<35:return None
    lo=max(lo,float(tr[:,2].min()));hi=min(hi,float(tr[:,2].max()))
    if hi-lo<2.5:return None
    scene=Scene(dict(pipe=[[x,lo],[x,hi]],pipe_radius=z,obstacle_count=0,pillar_radius=.2,pillar_height=4,lateral=0,
            wind_xy=[-.52,0.],background=.04,sigma=.007,tau=.32,reflection=0,wall_y=-10))
    t=np.arange(tr[0,0],tr[-1,0],.1)
    p=np.stack([np.interp(t,tr[:,0],v) for v in tr[:,1:4].T],1)
    p[:,2]-=.25
    # Virtual instrument only. Estimator gets measurements and detected geometry.
    rng=np.random.default_rng(seed)
    truth=[] if clean else [scene.length*v for v in (.19,.54,.84)]
    if gusts:
        import gust
        scene.c['sigma']=.012
        measured,y,received,params=gust.simulate(scene,t,p,truth,rng)
        fit=gust.invert(scene,t,p,measured,y,received)
        wind_std=.003
    else:
        wind=np.array([[-.51,.026],[-.46,-.042],[-.54,.065]])[np.arange(len(t))*3//len(t)]
        measured=wind+rng.normal(0,.002,wind.shape)
        raw=changing_wind(p,source(scene,truth),wind,scene.c)@np.array([1.6,1.25,1.45][:len(truth)])
        y=.04+sensor(t,raw,.35)+rng.normal(0,.007,len(t))
        fit=estimate(scene,t,p,y,[0],measured,resolve_peaks=True,wind_std=wind_std)
    hit=sorted(fit['arcs_m'])
    report=dict(synthetic=True,wind_std=wind_std,seed=seed,observed_at=float(t[-1]),points=[[x,lo+j,z] for j in hit],
             expected_y=[lo+j for j in truth],fit=fit,
             errors=(np.abs(np.array(truth)-np.array(hit)).tolist() if len(truth)==len(hit) else None))
    if gusts:
        report['gusts']=params
        if save:np.savetxt(folder/'wind_packets.csv',np.c_[t,received,p,measured,y],delimiter=',',header='sample,arrival,x,y,z,wx,wy,synthetic')
    if save:
        np.savetxt(folder/'measurements.csv',np.c_[t,p,measured,y],delimiter=',',header='t,x,y,z,wx,wy,synthetic')
        temp=folder/'gas.tmp';temp.write_text(json.dumps(report,indent=2));temp.replace(folder/'gas.json')
    return report
