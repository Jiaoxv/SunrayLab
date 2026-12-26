"""Online anomaly confirmation. Inputs are scalar sensor readings and fused RGB-D."""
import csv
import numpy as np
from pipe_route import recent,Rotation
from blind_policy import world

def candidate(rows,q,h,yaw,sign,extended=True):
    if len(rows)<12 or not len(q):return
    t,x,y,z,v=np.array(rows).T
    if np.sum(v>.02)<8 or v.max()<.035:return
    u=sign*Rotation.from_euler('z',-yaw).apply(np.c_[x,y,z])[:,1]
    peak=np.average(u,weights=np.maximum(0,v-.65*v.max()))
    if h['u']-peak<.8 or v[-3:].mean()>.82*v.max():return
    a,b,c,s=q.T
    b=b*sign
    # On larger offsets, accept only an isolated, well-tracked riser
    # inside the recently measured header and within one camera half-span.
    width=(h['hi']-h['lo'])/2
    search=max(1.85,min(3.1,width)) if extended else 1.85
    mask=(abs(a-h['x'])<.22)&(abs(b-peak)<search)&(c>h['z']+.22)
    if mask.sum()<60:return
    candidates=[]
    order=np.flatnonzero(mask);order=order[np.argsort(b[order])]
    for idx in np.split(order,np.flatnonzero(np.diff(b[order])>.16)+1):
        if len(idx)<60 or np.unique(s[idx]).size<4 or np.ptp(c[idx])<.65 or np.ptp(b[idx])>.45:continue
        mid=float(np.median(b[idx]))
        if abs(mid-peak)>=1.85 and (not h['lo']<mid<h['hi'] or np.unique(s[idx]).size<8 or np.ptp(c[idx])<1.):continue
        candidates.append((abs(mid-peak),mid,float(np.percentile(c[idx],99))))
    if not candidates:return
    candidates.sort()
    if len(candidates)>1 and candidates[1][0]-candidates[0][0]<.35:return
    _,mid,top=candidates[0]
    if abs(mid-peak)>=1.85 and len(candidates)!=1:return
    return dict(u=mid,top=top,peak=float(peak),value=float(v.max()),extended=bool(abs(mid-peak)>=1.85))

def profile(rows):
    a=np.array(rows)
    if len(a)<18 or np.ptp(a[:,3])<1.15 or a[:,4].max()<.02:return None
    v=np.convolve(a[:,4],np.ones(5)/5,mode='valid')
    z=a[2:-2,3]
    i=v.argmax()
    if i<2 or i>=len(v)-2 or min(v[i]-v[0],v[i]-v[-1])<.006:return None
    return float(np.average(z,weights=np.maximum(0,v-.94*v[i])))

class Review:
    def __init__(self,pos,now):
        import rospy
        from std_msgs.msg import Float32
        self.rows=[];self.done=False
        self.file=open('instrument.csv','w',buffering=1)
        w=csv.writer(self.file);w.writerow(['t','x','y','z','signal'])
        def receive(m):
            try:r=[now(),*pos(),m.data]
            except KeyError:return
            w.writerow(r);self.rows.append(r)
        self.sub=rospy.Subscriber('/lab/tracer',Float32,receive,queue_size=1)
    def inspect(self,folder,h,start,yaw,sign,go,now,event,sleep):
        if self.done:return False
        if not self.rows or now()-self.rows[-1][0]>.55:raise RuntimeError('missing tracer stream')
        rows=[r for r in self.rows if r[0]>max(start,now()-18)]
        if not rows or max(r[-1] for r in rows)<.035:return False
        hit=candidate(rows,recent(folder,max(start,now()-15),yaw),h,yaw,sign)
        if not hit:return False
        self.done=True
        return self.scan(hit,h,yaw,sign,go,now,event,sleep)
    def scan(self,hit,h,yaw,sign,go,now,event,sleep):
        event('anomaly',hit)
        def move(tag,x,u,z):
            go('free_tracer_'+tag,*world(yaw,sign,x,u,z),speed=.55)
            sleep(.65)
        u=hit['u'];x=h['x']-1.3
        low=h['z']-.35;high=min(5.3,hit['top']+.45)
        move('align',h['x']-1.7,u,h['z'])
        move('low',x,u,low)
        t0=now()
        move('up',x,u,high)
        t1=now()
        move('down',x,u,low)
        up=profile([r for r in self.rows if t0<=r[0]<t1])
        down=profile([r for r in self.rows if r[0]>=t1])
        result=dict(up=up,down=down)
        if up is not None and down is not None and abs(up-down)<.75 and h['z']<=(up+down)/2<=hit['top']:
            result['point']=world(yaw,sign,h['x'],u,(up+down)/2).tolist()
            event('localized',result)
        else:event('uncertain',result)
        move('back',h['x']-1.7,u,h['z'])
        move('resume',h['x']-1.7,h['u'],h['z'])
        return True
