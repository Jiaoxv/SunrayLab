"""Read-only online decisions for a chain of orthogonal headers, in scan order.
Local +y is the direction of travel. No predetermined number or order of walls.
"""
from collections import deque
import json,sys
from pathlib import Path
import numpy as np
from pipe_route import line,elbow,read,Rotation

def evidence(pts,h):
    found=[]
    for sign in (1,-1):
        a=pts.copy()
        a[:,0]=sign*(a[:,0]-h['x'])
        hit=elbow(a,dict(h,x=0.))
        if hit and hit['span']>1.0 and -.45<hit['edge']-h['hi']<3.0:
            found.append(('right' if sign==1 else 'left',hit['edge']))
    x,u,z,t=pts.T
    feed=(abs(x-h['x'])<.12)&(abs(u-h['hi'])<.17)&(z<h['z']-.18)
    if len(np.unique(t[feed]))>=3 and np.ptp(z[feed])>.6:
        found.append(('drop',float(np.median(u[feed]))))
    return found

class Chain:
    def __init__(self):
        self.rows=deque()
        self.votes=deque(maxlen=3)
        self.heading=None
        self.done=False
        self.events=[]
        self.last=-np.inf
    def update(self,t,p,yaw,q):
        if self.done or t<=self.last:return
        if t-self.last>2:
            self.rows.clear();self.votes.clear()
        self.last=t
        if not .8<p[2]<3.7 or len(q)<15:return
        if self.heading is None:self.heading=round(yaw/(np.pi/2))*np.pi/2
        if np.cos(yaw-self.heading)<.987:return
        R=Rotation.from_euler('z',-self.heading)
        v=R.apply(p)
        while self.rows and self.rows[0][0]<t-5:self.rows.popleft()
        self.rows.append((t,np.c_[R.apply(q),np.full(len(q),t)]))
        pts=np.vstack([a for _,a in self.rows])
        h=line(pts)
        if not h or h['hi']<v[1]+.2 or h['x']<v[0]+.3:
            self.votes.clear();return
        matches=evidence(pts,h)
        if len(matches)!=1:
            self.votes.clear();return
        kind,u=matches[0]
        # A stale stack must not cast new votes without current observations.
        new=self.rows[-1][1]
        near=np.abs(new[:,1]-u)<.18
        if kind=='drop':near &= (new[:,2]<h['z']-.18)&(abs(new[:,0]-h['x'])<.12)
        else:near &= (abs(new[:,2]-h['z'])<.115)&((new[:,0]-h['x'])*(1 if kind=='right' else -1)>.28)
        if near.sum()<3:
            self.votes.clear();return
        self.votes.append((kind,[h['x'],u,h['z']],t))
        if len(self.votes)<3 or len(set(k for k,_,_ in self.votes))!=1:return
        coords=np.array([a for _,a,_ in self.votes])
        if np.ptp(coords,axis=0).max()>.18 or t-self.votes[0][2]>3:return
        point=R.inv().apply(np.median(coords,axis=0))
        if any(np.linalg.norm(point-e['point'])<.6 for e in self.events):
            kind='loop'
        self.done=kind in ('loop','drop')
        angle=None if self.done else self.heading+(-1 if kind=='right' else 1)*np.pi/2
        event=dict(t=t,kind=kind,point=point.tolist(),yaw=self.heading,next_yaw=angle,
                   votes=[ts for _,_,ts in self.votes])
        self.events.append(event)
        self.heading=angle
        self.rows.clear();self.votes.clear()
        return event

def replay(folder):
    c=Chain()
    for path in sorted(folder.glob('frame_*.npz')):
        t,q=read(path)
        with np.load(path) as f:
            c.update(t,f['p'],Rotation.from_quat(f['rotation']).as_euler('xyz')[2],q)
        if c.done:break
    return dict(closed=c.done,events=c.events)
if __name__=='__main__':
    result=replay(Path(sys.argv[1]))
    print(result)
    Path(sys.argv[2]).write_text(json.dumps(result,indent=2))
