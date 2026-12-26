"""Sensor-only vertical continuation requests in the current wall frame."""
import numpy as np
from pipe_route import read,Rotation

def uprights(rows,x,z):
    samples=[]
    for t,q in rows:
        if not len(q):continue
        band=q[(abs(q[:,0]-x)<.14)&(q[:,2]>z+.24)]
        if len(band)<10:continue
        for g in np.split(band[band[:,1].argsort()],np.flatnonzero(np.diff(np.sort(band[:,1]))>.12)+1):
            if len(g)<10 or np.ptp(g[:,1])>.25 or np.ptp(g[:,2])<.65:continue
            samples.append((float(np.median(g[:,1])),t,float(np.percentile(g[:,2],98))))
    if not samples:return []
    a=np.array(sorted(samples))
    out=[]
    for g in np.split(a,np.flatnonzero(np.diff(a[:,0])>.30)+1):
        n=len(np.unique(g[:,1]))
        if n<3 or np.ptp(g[:,0])>.48:continue
        out.append(dict(u=float(np.median(g[:,0])),frames=n,top=float(np.sort(g[:,2])[-3])))
    return out

def request(folder,first,angle,x,z,start,end):
    R=Rotation.from_euler('z',-angle)
    def frames():
        for f in sorted(folder.glob('frame_*.npz')):
            if int(f.stem[6:])<1000*first:continue
            t,q=read(f)
            if len(q):yield t,R.apply(q)
    risers=uprights(frames(),x,z)
    if not risers:return dict(risers=[],passes=[])
    lo=max(start,risers[0]['u']-1.)
    hi=min(end,risers[-1]['u']+1.)
    if hi-lo<.35:return dict(risers=risers,passes=[])
    mid=float(np.clip(np.median([a['top'] for a in risers])-.24,z+1.95,z+2.24))
    return dict(risers=risers,passes=[mid,min(7.08,mid+2.35)],lo=lo,hi=hi)
