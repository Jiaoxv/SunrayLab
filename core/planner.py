"""Local 2-D visibility planner. Inputs are ray hits and ordered pipe vertices."""
import numpy as np
from scipy.sparse.csgraph import dijkstra
def detect(hits):
    if len(hits)<6:return []
    x=hits[:,:2]
    groups=np.split(x,np.flatnonzero(np.linalg.norm(np.diff(x,axis=0),axis=1)>.10)+1)
    found=[]
    for b in groups:
        if len(b)<6:continue
        D=np.c_[2*b,np.ones(len(b))]
        sol,_,rank,_=np.linalg.lstsq(D,(b*b).sum(1),rcond=None)
        if rank<3:continue
        r=np.linalg.norm(b-sol[:2],axis=1)
        if .105<r.mean()<.21 and r.std()<.01:found.append(np.r_[sol[:2],r.mean()])
    return found
def route(x,y,obs,rim=.235):
    if not len(obs):return [y.copy()]
    rad=obs[:,2]+rim
    if np.min(np.linalg.norm(obs[:,:2]-y,axis=1)-rad)<0:raise ValueError('waypoint obstructed')
    theta=np.arange(24)*np.pi/12
    ring=np.c_[np.cos(theta),np.sin(theta)]
    nodes=np.vstack([x,y,*[q[:2]+ring*(r+.035) for q,r in zip(obs,rad)]])
    p=nodes[:,None,:];d=nodes[None,:,:]-p
    l=(d*d).sum(-1);weights=np.sqrt(l)
    for ob,r in zip(obs,rad):
        t=np.clip(((ob[:2]-p)*d).sum(-1)/np.maximum(l,1e-9),0,1)
        dist=np.linalg.norm(ob[:2]-p-t[...,None]*d,axis=-1)
        weights[dist<r]=0
    lengths,parents=dijkstra(weights,indices=0,return_predecessors=True)
    if not np.isfinite(lengths[1]):raise ValueError('no clearance-preserving route')
    k=1;result=[]
    while k:
        result.append(nodes[k]);k=int(parents[k])
    return result[::-1]
class Policy:
    def __init__(self,vertices):
        self.goals=list(np.asarray(vertices,float))
        self.obstacles=[];self.path=[];self.events=[];self.idx=0;self.plans=0
    def step(self,t,x,hits):
        changed=False
        for ob in detect(hits):
            if not any(np.linalg.norm(q[:2]-ob[:2])<.09 for q in self.obstacles):
                self.events.append([t,'scan',*ob.tolist()])
                self.obstacles.append(ob);changed=True
        if self.idx==len(self.goals):return np.zeros(2)
        target=self.goals[self.idx]
        if np.linalg.norm(x-target)<.045:
            self.events.append([t,'arrive',self.idx,*x.tolist()])
            self.idx+=1;self.path=[]
            return np.zeros(2)
        if changed or not self.path:
            self.path=route(x,target,np.array(self.obstacles))
            self.plans+=1
            self.events.append([t,'plan',self.idx,len(self.path),len(self.obstacles)])
        while len(self.path)>1 and np.linalg.norm(x-self.path[0])<.075:self.path.pop(0)
        delta=self.path[0]-x
        return delta*min(2.6,.48/max(np.linalg.norm(delta),1e-10))
def review_points(scene,est,seen):
    choices=[]
    for k in np.argsort(-np.asarray(est['strength'])):
        center=scene.at(est['arcs_m'][k])
        # Non-contact review near a fitted hotspot, clear of detected posts.
        for v in [[0,0],[0,-.22],[0,.22],[-.22,0],[.22,0],[0,-.45],[0,.45]]:
            g=center+v
            if all(np.linalg.norm(ob[:2]-g)>ob[2]+.285 for ob in seen):
                choices.append(g);break
    return choices[:3]
