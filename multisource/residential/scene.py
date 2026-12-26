"""Geometry shared by the synthetic experiment, Gazebo export and log review."""
import csv,json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from legacy import make_pipe_world as world

ROOT=Path(__file__).resolve().parent
def read(path):
    return json.loads(Path(path).read_text(encoding='utf-8-sig'))
def dump(path,d):
    Path(path).write_text(json.dumps(d,indent=2,ensure_ascii=False,allow_nan=False,
        default=lambda v:v.tolist()),encoding='utf8')
def table(path,headers,rows):
    with Path(path).open('w',encoding='utf8',newline='') as f:
        w=csv.writer(f);w.writerow(headers.split(','));w.writerows(rows)
def project(x,p):
    a=p[:-1];v=np.diff(p,axis=0)
    u=np.clip(((x[:,None]-a)*v).sum(-1)/np.sum(v*v,axis=1),0,1)
    delta=np.linalg.norm(x[:,None]-a-u[...,None]*v,axis=-1)
    j=delta.argmin(1);ii=np.arange(len(x));l=np.linalg.norm(v,axis=1)
    return delta[ii,j],np.r_[0,l.cumsum()][j]+l[j]*u[ii,j]
def clearance(x,obs,r):
    # Continuous point-to-segment distance in plan view. Conservative at any height.
    moving=np.linalg.norm(np.diff(x,axis=0),axis=1)>1e-10
    if not moving.any():return float(np.min(np.linalg.norm(obs[:,:2]-x[0],axis=1)-obs[:,2]-r))
    line=x[np.r_[True,moving]]
    return float(np.min(project(obs[:,:2],line)[0]-obs[:,2]-r))
class Scene:
    def __init__(self,c):
        self.c=c
        self.p=np.array(c['pipe'],float)
        self.d=np.diff(self.p,axis=0)
        self.l=np.linalg.norm(self.d,axis=1)
        if not len(self.l) or np.min(self.l)<.001 or not np.isfinite(self.p).all():raise ValueError('pipe')
        self.s=np.r_[0,self.l.cumsum()]; self.length=self.s[-1]
        self.u=self.d/self.l[:,None]
        self.ox=world.build_obstacles(self.p.tolist(),c['obstacle_count'],c['pillar_radius'],c['pillar_height'],c['lateral'],0.)
        self.obs=np.array([[*map(float,m.findtext('pose').split()[:2]),c['pillar_radius']] for m in ET.fromstring('<root>'+self.ox+'</root>').findall('model')]).reshape(-1,3)
    def at(self,s):
        return np.stack([np.interp(s,self.s,v) for v in self.p.T],-1)
    def export(self,out):
        name='pipe_line'
        target=out/'models'/name;target.mkdir(exist_ok=True,parents=True)
        (target/'model.config').write_text(world.MODEL_CONFIG.format(name=name),encoding='utf8')
        (target/'model.sdf').write_text(world.build_model_sdf(name,self.p.tolist(),self.c['pipe_radius'],True),encoding='utf8')
        text,_=world.build_world(None,name,self.ox)
        ET.fromstring(text)
        (out/'sunray_pipe.world').write_text(text,encoding='utf8')
        dump(out/'waypoints.json',dict(pipe=self.p,height=self.c['height']))
    def route(self,inflation=.25,speed=.5,spacing=.04):
        # Kinematic surrogate. Smooth sidestep away from each pillar on its segment.
        # Stop at each turn; smoothstep in time. Not a model of EGO or PX4.
        positions=[];times=[];t=0.
        for j,(a,b,L,u) in enumerate(zip(self.p,self.p[1:],self.l,self.u)):
            n=np.array([-u[1],u[0]])
            def offsets(x):
                q=a+x[:,None]*u
                for ox,oy,r in self.obs:
                    h=np.array([ox,oy])-a; center=h@u; side=h@n
                    if not (0<center<L and abs(side)<.6):continue
                    w=min(.83,center,L-center)
                    shape=.5*(1+np.cos(np.pi*np.clip((x-center)/w,-1,1)))
                    q-=np.sign(side or 1.)*max(0.,r+inflation+self.c['body_radius']-abs(side))*shape[:,None]*n
                return q
            k=int(np.ceil(L/spacing))
            nodes=offsets(np.linspace(0,L,k+1))
            dist=np.r_[0,np.linalg.norm(np.diff(nodes,axis=0),axis=1).cumsum()]
            steps=int(np.ceil(1.5*dist[-1]/speed*10))
            f=np.linspace(0,1,steps+1); arc=dist[-1]*f*f*(3-2*f)
            q=np.column_stack([np.interp(arc,dist,v) for v in nodes.T])
            positions.extend(q[int(j>0):]);times.extend((t+np.arange(len(q))/10)[int(j>0):]);t+=steps/10
        return np.array(times),np.c_[positions,np.full(len(times),self.c['height'])]
    def audit(self,t,xyz):
        if len(t)<2 or not np.isfinite(xyz).all() or not np.isfinite(t).all() or np.any(np.diff(t)<=0):raise ValueError('clock/position')
        x=xyz[:,:2]
        e,s=project(x,self.p)
        bins=int(np.ceil(self.length/.25))
        cover=np.mean(np.histogram(s,bins,range=(0,self.length))[0]>0)
        low=int(np.sum(xyz[:,2]<.3)); j=0
        for q in x:
            if j<len(self.p) and np.linalg.norm(q-self.p[j])<=.4:j+=1
        gap=np.max(np.diff(t))
        valid=bool(len(t)>=100 and j==len(self.p) and cover>=.9 and gap<=.5 and not low)
        clear=clearance(x,self.obs,self.c['body_radius']) if len(self.obs) else None
        return dict(n=len(t),mean_m=e.mean(),max_m=e.max(),p95_m=np.percentile(e,95),rmse_m=np.sqrt(np.mean(e**2)),duration_s=t[-1]-t[0],
                    cover=cover,vertices=j,low=low,max_gap_s=gap,min_clearance_m=clear,data_ok=valid,
                    geometry_ok=bool(valid and clear is not None and clear>0))

