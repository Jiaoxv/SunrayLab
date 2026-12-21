"""Rolling local geometry for the isolated simulator. Distances in metres."""
import numpy as np
from scipy.spatial import cKDTree

def axes(yaw):
    n=np.array([np.cos(yaw),np.sin(yaw)])
    return n,np.array([-n[1],n[0]])

def portal(point,yaw,next_yaw,standoff):
    # Offset the measured intersection outwards along both facade normals.
    n,_=axes(yaw)
    m,_=axes(next_yaw)
    if abs(n@m)>.01:raise ValueError('non-orthogonal facades')
    return np.asarray(point[:2])-n*standoff[0]-m*standoff[1]

def steer(points,delta,cap):
    """Score straight and lateral two-leg local paths. None requests braking."""
    pts=np.asarray(points)
    if pts.ndim!=2 or pts.shape[1]!=3 or not np.isfinite(pts).all():return None
    obs=pts[(pts[:,2]>-.55)&(pts[:,2]<.52),:2]
    reach=float(np.linalg.norm(delta))
    if reach<.01:return np.zeros(2),0.,0.
    unit=delta/reach
    perp=np.array([-unit[1],unit[0]])
    length=min(1.55,reach)
    offsets=np.array([0,.25,-.25,.52,-.52,.82,-.82,1.12,-1.12,1.4,-1.4])
    mid=unit*min(.80,length*.7)+perp*offsets[:,None]
    end=length*unit+perp*offsets[:,None]*min(1.,max(0.,reach-length))
    a=np.linspace(0.,1.,17)[None,:,None]
    paths=np.concatenate([a*mid[:,None],(1-a)*mid[:,None]+a*end[:,None]],axis=1)
    if not len(obs):return None
    distances=cKDTree(obs).query(paths)[0]
    clearance=distances.min(axis=1)
    cost=abs(offsets)+4*np.maximum(.81-clearance,0.)
    cost[clearance<.64]=np.inf
    i=int(np.argmin(cost))
    if not np.isfinite(cost[i]):return None
    target=mid[i] if i else length*unit
    return target*min(1.,cap/np.linalg.norm(target)),float(clearance[i]),float(offsets[i])
