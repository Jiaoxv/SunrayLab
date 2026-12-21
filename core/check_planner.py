from scene import *
from planner import *
from gas import *
import contextlib,io
def simulate_case(extra=True,offset=.25,speed=.48,seed=1):
    c=read(ROOT/'config/scene.json');c['lateral']=offset
    with contextlib.redirect_stdout(io.StringIO()):s=Scene(c)
    a=Policy(s.p)
    x=np.array([.5,0.]);v=np.zeros(2)
    pos=[];t=[];truth=s.obs.copy()
    for i in range(751):
        k=i/10
        if extra and i==90:truth=np.vstack([truth,[3.3,1.5,.15]])
        angle=np.arange(720)*np.pi/360
        u=np.c_[np.cos(angle),np.sin(angle)]
        rel=truth[:,:2]-x
        projection=u@rel.T
        r=projection**2-(rel**2).sum(1)+truth[:,2]**2
        lengths=np.where(r>=0,projection-np.sqrt(np.maximum(r,0)),99)
        d=np.where(lengths>0,lengths,99).min(1)
        pts=(x+u*d[:,None])[d<2.15]
        pos.append([*x,1.]);t.append(k)
        vel=a.step(k,x,pts)*(speed/.48)
        if a.idx==len(a.goals):break
        for j in range(25):
            v+=.004*(np.clip(6*(vel-v),-1.5,1.5)+[.04*np.sin(k),.04*np.cos(1.2*k)])
            x+=.004*v
    t=np.asarray(t);p=np.asarray(pos)
    m=s.audit(t,p)
    if extra:m['min_clearance_m']=min(m['min_clearance_m'],clearance(p[90:,:2],truth[-1:],.1))
    g=p.copy();g[:,2]-=.25
    y=simulate(s,t,g,np.random.default_rng(seed),c['source_arcs'],c['strength'])
    e=evaluate(s,inverse(s,t,g,y),c['source_arcs'])
    return a,m,e
if __name__=='__main__':
    for extra in [False,True]:
        a,m,e=simulate_case(extra)
        print(a.events,m,e)
        assert m['geometry_ok'] and m['min_clearance_m']>.06 and e['tp']==2

