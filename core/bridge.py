"""Map-frame alignment. Pose columns use metres, xyzw, ns. Never publish commands."""
from scene import *
from scipy.spatial.transform import Rotation,Slerp
from gas import inverse
def records(path):
    with open(path,encoding="utf-8-sig",newline='') as f:return list(csv.DictReader(f))
def times(rows):
    t=np.array([int(r['t_ns']) for r in rows],dtype=np.int64)
    if len(t)<2 or t[0]<0 or np.any(np.diff(t)<=0):raise ValueError('time order')
    return t
def values(rows,keys):
    v=np.array([[float(r[k]) for k in keys.split()] for r in rows])
    if not np.isfinite(v).all():raise ValueError("nonfinite")
    return v
class Poses:
    def __init__(self,rows,frame):
        if any(r['frame']!=frame for r in rows):raise ValueError('wrong frame')
        self.t=times(rows);self.xyz=values(rows,'x y z')
        q=values(rows,'qx qy qz qw')
        if np.max(abs(np.linalg.norm(q,axis=1)-1))>.01:raise ValueError("quaternion")
        self.rel=(self.t-self.t[0])*1e-9
        # A 180 degree turn admits two equally short arcs. Insert an explicit
        # intermediate rotation so SciPy releases agree regardless of q vs -q.
        q=q/np.linalg.norm(q,axis=1,keepdims=True)
        knots=[self.rel[0]]
        rotations=[q[0]]
        for i in range(1,len(q)):
            if abs(q[i-1]@q[i])<1e-12:
                pair=q[i-1:i+1].copy()
                for v in pair:
                    if v[np.argmax(np.abs(v))]<0:v*=-1
                mid=pair[0]+pair[1]
                knots.append(.5*(self.rel[i-1]+self.rel[i]))
                rotations.append(mid/np.linalg.norm(mid))
            knots.append(self.rel[i])
            rotations.append(q[i])
        self.rot=Slerp(knots,Rotation.from_quat(np.asarray(rotations)))
    def transform(self,t,local,maxgap=250000000):
        if np.min(t)<self.t[0] or np.max(t)>self.t[-1]:raise ValueError("pose extrapolation")
        j=np.clip(np.searchsorted(self.t,t),1,len(self.t)-1)
        if np.any(self.t[j]-self.t[j-1]>maxgap):raise ValueError('pose gap')
        dt=(np.asarray(t,dtype=np.int64)-self.t[0])*1e-9
        pos=np.stack([np.interp(dt,self.rel,v) for v in self.xyz.T],-1)
        return pos+self.rot(dt).apply(local)
def supported(scene,rows):
    ok=set();last=-1;seen=set()
    for r in rows:
        if r['frame']!=scene.c['frame']:raise ValueError('track frame')
        t=int(r['t_ns']);i=int(r['id'])
        if t<last or i in seen and last==t:raise ValueError('duplicate or unordered')
        if t!=last:seen.clear()
        seen.add(i);last=t
        if r['observed']=='0':continue
        if r['observed']!='1' or i<1:raise ValueError('track state')
        x=values([r],'x y z ux uy uz r_m length_m')[0]
        if abs(np.linalg.norm(x[3:6])-1)>.02 or x[7]<=0:raise ValueError('track vector')
        if abs(x[6]-scene.c['pipe_radius'])>.015 or abs(x[2]-scene.c['pipe_radius'])>.12:continue
        d,s=project(x[None,:2],scene.p)
        j=np.clip(np.searchsorted(scene.s,s[0],side='right')-1,0,len(scene.l)-1)
        if d[0]<.15 and abs(scene.u[j]@x[3:5])>.90:ok.add(int(j))
    return sorted(ok)
def process(scene,poses,gas,tracks):
    c=scene.c;p=Poses(poses,c['frame'])
    audit=scene.audit(p.rel,p.xyz)
    if not audit['data_ok']:raise ValueError("incomplete route or low altitude: "+str(audit))
    ts=times(gas)-int(c['gas_delay_ms']*1e6)
    if np.max(np.diff(ts))>500000000:raise ValueError("gas gap")
    if any(g['unit']!='sim' for g in gas):raise ValueError("inverse model only calibrated for synthetic sim units")
    if any(not p.t[0]<=int(r["t_ns"])<=p.t[-1] for r in tracks):raise ValueError("tracks outside session")
    xy=p.transform(ts,c['gas_offset_body_m'])
    available=supported(scene,tracks)
    y=values(gas,'value')[:,0];t=(ts-ts[0])*1e-9
    f=inverse(scene,t,xy,y,available)
    return dict(audit=audit,verified_segments=available,fit=f,probe=xy,t=t,values=y)
if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument("directory",type=Path)
    parser.add_argument("--scene",default=str(ROOT/'config/scene.json'))
    args=parser.parse_args()
    dump(args.directory/'replay.json',process(Scene(read(args.scene)),*[records(args.directory/f) for f in ('poses.csv','gas.csv','tracks.csv')]))
