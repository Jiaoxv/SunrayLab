"""Incremental riser selection with wind-aware corridor and spatial deduplication."""
from volume_review import Review,world,recent,Rotation,np

def select(rows,q,h,yaw,sign,wind,visited):
    if len(rows)<10 or len(q)<60:return
    t,x,y,z,v=np.asarray(rows).T
    if (v>.025).sum()<7 or v.max()<.04:return
    rot=Rotation.from_euler('z',-yaw)
    along=sign*rot.apply(np.c_[x,y,z])[:,1]
    flow=rot.apply([*wind,0])
    if flow[0]>-.15:return
    drift=np.clip(2.7*sign*flow[1]/abs(flow[0]),-2.,2.)
    peak=float(np.average(along,weights=np.maximum(v-v.max()*.75,0)))
    a,b,c,s=q.T;b=b*sign
    ok=(abs(a-h['x'])<.22)&(c>h['z']+.22)
    ix=np.flatnonzero(ok);ix=ix[np.argsort(b[ix])]
    choices=[]
    for g in np.split(ix,np.where(np.diff(b[ix])>.15)[0]+1):
        if len(g)<60 or np.unique(s[g]).size<5 or np.ptp(c[g])<.8 or np.ptp(b[g])>.45:continue
        u=float(np.median(b[g]))
        if not -.25<h['u']-u<3.8:continue
        # Separate overlapping plumes by scoring each branch in its own corridor.
        region=abs(along-u-drift)<2.8
        if region.sum()<7 or v[region].max()<.04:continue
        peak=float(np.average(along[region],weights=np.maximum(v[region]-v[region].max()*.75,0)))
        p=world(yaw,sign,h['x'],u,h['z'])
        if any(np.linalg.norm(p-r)<.75 for r in visited):continue
        local=v[abs(along-u-drift)<1.55]
        if len(local)<4 or local.mean()<.025:continue
        score=abs(u-peak+drift)+.25*abs(u-h['u'])
        choices.append((score,dict(u=u,top=float(np.percentile(c[g],99)),wind=wind.tolist(),peak=peak,drift=float(drift),value=float(v.max()))))
    if choices:return min(choices,key=lambda x:x[0])[1]

class MultiReview(Review):
    def __init__(self,pos,now):
        super().__init__(pos,now)
        import rospy
        from geometry_msgs.msg import Vector3
        from collections import deque
        self.wind=deque(maxlen=60);self.visited=[];self.cut=0
        self.sensor=rospy.Subscriber('/lab/anemometer',Vector3,lambda m:self.wind.append((now(),m.x,m.y)),queue_size=1)
    def inspect(self,folder,h,start,yaw,sign,go,now,event,sleep):
        if not self.rows or now()-self.rows[-1][0]>.55:raise RuntimeError('missing tracer')
        obs=np.array(list(self.wind))
        if len(obs)<10 or now()-obs[-1,0]>.6:raise RuntimeError('missing wind')
        rows=[r for r in self.rows if r[0]>max(start,self.cut,now()-14)]
        if not rows or max(r[-1] for r in rows)<.04:return False
        q=recent(folder,max(start,now()-16),yaw)
        hit=select(rows,q,h,yaw,sign,np.median(obs[:,1:],axis=0),self.visited)
        if not hit:return False
        self.visited.append(world(yaw,sign,h['x'],hit['u'],h['z']))
        self.scan(hit,h,yaw,sign,go,now,event,sleep)
        self.cut=now()
        return True
