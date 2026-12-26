"""Read-only exploration policy for RGB-D streams. No vehicle output."""
from pipe_route import line,elbow,read,Rotation,np,Path
from collections import deque
import json,sys

class Frontier:
    def __init__(self):
        self.axis=0
        self.rows=deque()
        self.confirm=deque(maxlen=3)
        self.events=[]
        self.farthest=-np.inf
    def update(self,t,p,yaw,q):
        a=self.axis
        if a>=3:return
        theta=-a*np.pi/2
        if np.cos(yaw-theta)<.987:return
        R=Rotation.from_euler('z',-theta)
        v=R.apply(p)
        if v[2]>3.7 or v[2]<.8:return
        self.farthest=max(self.farthest,v[1])
        if v[1]<self.farthest-.5:return
        while self.rows and self.rows[0][0]<t-5:self.rows.popleft()
        if len(q)<15:return
        self.rows.append((t,np.c_[R.apply(q),np.full(len(q),t)]))
        pts=np.vstack([row for _,row in self.rows])
        h=line(pts)
        if h is None:return
        hit=elbow(pts,h)
        if hit and hit['frames']>=3 and hit['span']>1.0:
            kind='corner';edge=hit['edge']
        else:
            # A descending feed connected to an otherwise terminal horizontal.
            z=pts[:,2];u=pts[:,1]
            feed=(abs(pts[:,0]-h['x'])<.12)&(abs(u-h['hi'])<.17)&(z<h['z']-.18)
            if np.unique(pts[feed,3]).size<3 or np.ptp(z[feed])<.6:
                self.confirm.clear();return
            kind='drop';edge=float(np.median(u[feed]))
        self.confirm.append((kind,edge))
        if len(self.confirm)<3 or len(set(x[0] for x in self.confirm))!=1:return
        coords=[x[1] for x in self.confirm]
        if np.ptp(coords)>.18:return
        point=R.inv().apply([h['x'],np.median(coords),h['z']])
        self.events.append(dict(kind=kind,t=t,axis=a,point=point.tolist(),ahead=float(edge-v[1])))
        self.axis=3 if kind=='drop' else a+1
        self.confirm.clear();self.rows.clear();self.farthest=-np.inf

def replay(folder):
    planner=Frontier()
    for path in sorted(folder.glob('frame_*.npz')):
        t,q=read(path)
        with np.load(path) as f:
            planner.update(t,f['p'],Rotation.from_quat(f['rotation']).as_euler('xyz')[2],q)
        if planner.axis==3:break
    return planner.events
if __name__=='__main__':
    for f in sys.argv[1:]:
        folder=Path(f);events=replay(folder);print(folder,events)
        (folder/'frontier.json').write_text(json.dumps(events,indent=2))
