"""Plane and elbow observations from recent color-segmented RGB-D frames."""
import numpy as np
from pathlib import Path
from scipy.spatial.transform import Rotation
from slam import pixels,EXTRINSIC
from functools import lru_cache

@lru_cache(96)
def read(path):
    with np.load(path) as f:
        d=f['depth'];rgb=f['rgb'];t=float(f['t'])
        if not len(rgb):return t,np.empty((0,3))
        r,g,b=rgb.astype(float).transpose(2,0,1)
        ok=(r>60)&(r>1.42*g)&(g>2*b)&(g>18)&(d>.25)&(d<9)
        p=f['p']+f['velocity']*(float(f['td'])-t)
        q=pixels(*d.shape)[ok]*d[ok,None]+EXTRINSIC
        return t,Rotation.from_quat(f['rotation']).apply(q)+p if len(q) else np.empty((0,3))

def recent(folder,start,angle):
    files=sorted(folder.glob('frame_*.npz'))[-65:]
    rows=[]
    for f in files:
        t,q=read(f)
        if t>=start and len(q)>15:
            rows.append(np.c_[Rotation.from_euler('z',-angle).apply(q),np.full(len(q),t)])
    return np.vstack(rows) if rows else np.empty((0,4))

def line(q):
    if len(q)<100:return None
    x,y,z,t=q.T
    H,X,Z=np.histogram2d(x,z,bins=[np.arange(-40,40,.14),np.arange(.4,5,.12)])
    i,j=np.unravel_index(H.argmax(),H.shape)
    ok=(abs(x-X[i]-.07)<.18)&(abs(z-Z[j]-.06)<.115)
    if ok.sum()<100 or np.unique(t[ok]).size<3 or np.ptp(y[ok])<.7:return None
    return dict(x=float(np.median(x[ok])),z=float(np.median(z[ok])),lo=float(np.percentile(y[ok],1)),hi=float(np.percentile(y[ok],99)))

def elbow(q,main):
    if main is None:return None
    x,y,z,t=q.T
    # The next wall runs perpendicular to the observed header.
    hit=(x>main['x']+.28)&(x<main['x']+3.4)&(abs(z-main['z'])<.115)&(y>main['hi']-1.1)
    if hit.sum()<60:return None
    v=np.median(y[hit])
    hit &= abs(y-v)<.14
    times=np.unique(t[hit])
    if len(times)<3 or np.ptp(x[hit])<.7:return None
    return dict(edge=float(np.median(y[hit])),frames=len(times),span=float(np.ptp(x[hit])))
