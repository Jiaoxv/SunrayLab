"""Counterfactual local-planner test on recorded low-altitude point clouds.
Coordinates for obstacles are relative to the recorded segment, never sent to ROS.
"""
from pathlib import Path
import csv,json,sys
from cloud_nav import steer,np
from scipy.spatial.transform import Rotation
from slam import pixels,EXTRINSIC

def reconstruct(path):
    with np.load(path) as f:
        d=f['depth'];valid=(d>.25)&(d<10)
        opt=pixels(*d.shape)[valid]*d[valid,None]+EXTRINSIC
        R=Rotation.from_quat(f['rotation'])
        points=np.vstack([R.apply(f['scan']),R.apply(opt[::3])+f['velocity']*(float(f['td'])-float(f['t']))])
        return points[(np.abs(points[:,2])<.52)&(np.linalg.norm(points[:,:2],axis=1)<6.5),:2]+f['p'][:2]

def trial(cloud,start,goal,kind,offset):
    u=(goal-start)/np.linalg.norm(goal-start)
    v=np.array([-u[1],u[0]])
    midpoint=(start+goal)*.5+v*offset
    if kind=='pole':
        a=np.linspace(0,2*np.pi,48,endpoint=False)
        obstacle=midpoint+.14*np.c_[np.cos(a),np.sin(a)]
    elif kind=='wall':
        obstacle=midpoint+np.linspace(-6,6,150)[:,None]*v
    else:obstacle=np.empty((0,2))
    world=np.vstack([cloud,obstacle])
    p=start.copy()
    trace=[p.copy()]
    nearest=np.inf
    turns=0
    for _ in range(250):
        q=world-p
        dist=np.linalg.norm(q,axis=1)
        nearest=min(nearest,float(dist.min()))
        if np.linalg.norm(goal-p)<.17:break
        sel=q[dist<6.5]
        step=steer(np.c_[sel,np.zeros(len(sel))],goal-p,.43)
        if step is None:break
        turns+=int(abs(step[2])>0)
        p=p+.22*step[0]
        trace.append(p.copy())
    reached=bool(np.linalg.norm(goal-p)<.17)
    blocked=bool(not reached and len(trace)<251 and (p-midpoint)@u<0)
    ok=nearest>=.63 and (blocked if kind=='wall' else reached and (kind!='pole' or turns>0))
    return dict(kind=kind,offset=offset,passed=bool(ok),reached=reached,blocked=blocked,turns=turns,
                closest_m=nearest,trace=np.round(trace,3).tolist(),obstacle=np.round(obstacle,3).tolist())

def run(folder,dest):
    with (folder/'navigation.csv').open() as f:rows=list(csv.DictReader(f))
    outputs=[]
    for label in ('north_entry','ne','east_entry','ne_back'):
        group=[r for r in rows if r['label']==label]
        if not group:continue
        t0,t1=float(group[0]['t']),float(group[-1]['t'])
        files=sorted(f for f in folder.glob('frame_*.npz') if t0<=int(f.stem[6:])/1000<=t1)
        cloud=np.vstack([reconstruct(p) for p in files])
        cloud=np.unique(np.round(cloud/.04),axis=0)*.04
        start=np.array([float(group[0][k]) for k in ('x','y')])
        goal=np.array([float(group[0][k]) for k in ('gx','gy')])
        runs=[trial(cloud,start,goal,k,y) for k,y in [('clear',0),('pole',0),('pole',-.25),('pole',.25),('wall',0)]]
        outputs.append(dict(label=label,frames=len(files),points=cloud.tolist(),goal=goal.tolist(),cases=runs))
        print(label,len(files),[(r['kind'],r['passed'],round(r['closest_m'],2)) for r in runs])
    dest.write_text(json.dumps(outputs))
if __name__=='__main__':run(*map(Path,sys.argv[1:]))
