"""Local LiDAR / depth scan-to-submap odometry in a leveled, facing-frame ENU system.
No SDF, simulated position, pipe dimensions or layout as inputs.
"""
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from collections import deque

EXTRINSIC=np.array([.13,0,.06])
def pixels(h,w):
    v,u=np.mgrid[:h,:w]
    return np.stack((np.ones_like(u),((w-1)/2-u)/(w*.5),((h-1)/2-v)/(w*.5)),axis=-1)
def laser(raw):
    x,y,z=raw.T
    return np.c_[x*.5+z*.86602540378,y,z*.5-x*.86602540378]+[.036,-.0155,.175]
def dominant(a,width,minimum,limit):
    if len(a)<minimum:return None
    count,edges=np.histogram(a,bins=np.arange(0,limit,width))
    j=np.argmax(np.convolve(count,[1,1,1],mode='same'))
    return float(edges[j]+width/2) if count[max(0,j-1):j+2].sum()>=minimum else None

def floor_plane(points,prior=None):
    q=points[(points[:,2]<-.007)&(np.linalg.norm(points[:,:2],axis=1)<10)]
    if prior is not None:
        q=q[abs(q[:,2]+prior)<.36]
    h=dominant(-q[:,2],.05,24,10)
    if h is None:return None
    p=q[abs(q[:,2]+h)<.18]
    for d in (.065,.028,.012):
        if len(p)<20:return None
        M=np.c_[p[:,:2],np.ones(len(p))]
        n=np.linalg.lstsq(M,p[:,2],rcond=None)[0]
        p=p[abs(M@n-p[:,2])<d]
    if len(p)<20 or np.linalg.norm(n[:2])>.10 or n[2]>-.01:return None
    if prior is not None and abs(-n[2]-prior)>.22:return None
    return n

def profiles(q,p,wall):
    # Find narrow vertical protrusions via height occupancy in local columns.
    q=q[(q[:,0]+p[0]<wall-.40)&(q[:,0]+p[0]>wall-1.45)&(q[:,2]+p[2]>.20)]
    if len(q)<30:return []
    h,edges=np.histogram(q[:,1],bins=np.arange(-5,5,.04))
    bins=np.nonzero(h>=24)[0]
    if not len(bins):return []
    out=[]
    for b in np.split(bins,np.where(np.diff(bins)>2)[0]+1):
        if b[-1]-b[0]>5:continue
        a=q[(q[:,1]>=edges[b[0]]-.03)&(q[:,1]<edges[b[-1]+1]+.03)]
        if len(a)<45 or np.ptp(a[:,2])<.69:continue
        z=np.unique(np.floor(a[:,2]/.1))
        if len(z)<8:continue
        # Account for the visible near arc of the cylindrical protrusion.
        center=np.median(a[:,1]);front=np.median(a[:,0])
        halfwidth=np.percentile(abs(a[:,1]-center),85)
        out.append(float(center*(1+np.clip(halfwidth,.02,.065)/max(front,1))))
    return out

def face_plane(q):
    q=q[(q[:,0]>.85)&(q[:,0]<8)&(abs(q[:,1])<4)]
    x=dominant(q[:,0],.06,120,9)
    if x is None:return None
    p=q[abs(q[:,0]-x)<.16]
    for d in (.055,.025):
        if len(p)<95 or np.ptp(p[:,1])<.45:return None
        M=np.c_[p[:,1:],np.ones(len(p))]
        n=np.linalg.lstsq(M,p[:,0],rcond=None)[0]
        p=p[abs(M@n-p[:,0])<d]
    if len(p)<90 or np.linalg.norm(n[:2])>.16:return None
    return n
def voxel(q,side):
    idx=np.floor(q/side).astype(np.int64)
    return q[np.unique((idx[:,0]*8192+idx[:,1])*8192+idx[:,2],return_index=True)[1]]
def align(q,tree,guess,dim):
    if tree is None or len(q)<16:return None,0
    p=guess.copy();score=0
    for cut in (.17,.12,.085,.065):
        dist,j=tree.query(q+p,distance_upper_bound=cut)
        ok=dist<cut
        if ok.sum()<14:return None,0
        delta=tree.data[j[ok]]-q[ok]-p
        shift=np.median(delta[:,dim])
        p[dim]+=shift
        score=int(ok.sum())
        if abs(shift)<.001:break
    return p[dim],score

class Mapper:
    def __init__(self):
        self.p=np.zeros(3);self.base=None;self.t=None;self.offset=None
        self.frames=deque(maxlen=12);self.local=None;self.dense=None
        self.path=[];self.last=None;self.fixed=[];self.landmarks=[]
        self.loop_count=0;self.wall=None;self.conf=0;self.speed=np.zeros(3)
        self.directions=None;self.near_plane=None;self.latest_wall=-100;self.last_floor=-100
    def step(self,t,scan,depth,quat,velocity,delay=0.):
        if self.t is not None and t<=self.t:return None
        dt=0 if self.t is None else min(1.45,t-self.t)
        R=Rotation.from_quat(quat)
        ground=floor_plane(R.apply(scan),self.p[2]+dt*velocity[2] if self.t else None)
        if ground is not None:
            R=Rotation.from_rotvec([-ground[1],ground[0],0])*R
            self.last_floor=t
        if self.directions is None:self.directions=pixels(*depth.shape)
        valid=(depth>.2)&(depth<10)&np.isfinite(depth)
        optical=self.directions[valid]*depth[valid,None]+EXTRINSIC
        sample=R.apply(optical[::4])
        face=face_plane(sample)
        if face is not None:
            R=Rotation.from_rotvec([0,0,np.arctan(face[0])])*R
            self.latest_wall=t
        cloud=R.apply(optical)+np.clip(velocity,-1,1)*delay
        rays=R.apply(scan)
        if self.t is None:
            if face is None or ground is None:return None
            self.p[2]=-ground[2];self.base=self.p.copy()
            self.wall=float(np.median(cloud[abs(cloud[:,0]-face[2])<.055,0]))
        old=self.p.copy()
        v=np.clip(velocity,-.9,.9)
        pred=old+v*dt
        if ground is not None:
            h=-ground[2]
            pred[2]=h if h<.85 else .82*h+.18*pred[2]
        if face is not None:
            columns=cloud[:,0];wall=columns[abs(columns+pred[0]-self.wall)<.17]
            if len(wall)>180:
                near=wall[abs(wall+pred[0]-self.wall)<.08]
                pred[0]=.16*pred[0]+.84*(self.wall-np.median(near if len(near)>150 else wall))
        # Match nonplanar samples and depth discontinuities; floor and the broad
        # facade are degenerate along the wall, and excluded for lateral ICP.
        # For a stand-alone rack in front of a recessed facade, infer a separate
        # foreground plane. Estimate its position from contiguous measured returns.
        if self.wall>4.0:
            f=cloud[(cloud[:,0]+pred[0]<self.wall-1.2)&(cloud[:,0]+pred[0]>1.)&(cloud[:,2]+pred[2]>.22)]
            offset=dominant(f[:,0]+pred[0],.045,100,8)
            if offset is not None:
                band=f[abs(f[:,0]+pred[0]-offset)<.09]
                if len(band)>90 and np.ptp(band[:,1])>1.:
                    measured=np.median(band[:,0])
                    if self.near_plane is None:self.near_plane=measured+pred[0]
                    delta=self.near_plane-measured-pred[0]
                    if abs(delta)<.2:pred[0]+=.70*delta
        self.feature_wall=self.wall if self.near_plane is None else self.near_plane+.72
        allpts=np.vstack([cloud,rays])
        relx=self.feature_wall-pred[0]-allpts[:,0]
        pick=(relx>.40)&(relx<1.6)&(allpts[:,2]+pred[2]>.21)&(abs(allpts[:,1])<5.0)
        obj=voxel(allpts[pick],.038)
        # A vertical profile provides a translation constraint along the facade.
        if len(obj):
            bins=np.rint(obj[:,1]/.035).astype(int)
            hi=np.full(400,-np.inf);lo=-hi
            np.maximum.at(hi,bins+200,obj[:,2]);np.minimum.at(lo,bins+200,obj[:,2])
            obj=obj[(hi-lo)[bins+200]>.26]
        # Scan-to-keyframe matching on returns not on a dominant plane.
        extra=voxel(rays[(rays[:,2]+pred[2]>.20)&(abs(rays[:,0]+pred[0]-self.wall)>.22)&(np.linalg.norm(rays,axis=1)<9)],.07)
        candidates=profiles(cloud,pred,self.feature_wall)
        residual=[]
        for c in candidates:
            if self.landmarks:
                j=min(self.landmarks,key=lambda k:abs(k-c-pred[1]))
                if abs(j-c-pred[1])<.21:residual.append(j-c-pred[1])
        y,n=align(obj,self.local,pred,1)
        if residual:
            pred[1]+=.64*np.clip(np.median(residual),-.09,.09)
        elif y is not None and abs(y-pred[1])<.16:
            pred[1]+=.84*(y-pred[1])
        else:
            y,n=align(extra,self.dense,pred,1)
            if y is not None:pred[1]+=.50*np.clip(y-pred[1],-.08,.08)
        for c in candidates:
            y=c+pred[1]
            if all(abs(k-y)>.34 for k in self.landmarks):self.landmarks.append(y)
        if face is None:
            x,m=align(extra,self.dense,pred,0)
            if x is not None:pred[0]+=.75*np.clip(x-pred[0],-.10,.10)
        # Re-match a visited, non-adjacent keyframe on the return path.
        revisit=[k for k in self.fixed if t-k[0]>12 and np.linalg.norm(pred-k[1])<.60]
        if revisit and len(obj)>25 and self.p[2]>1.2 and not residual:
            k=min(revisit,key=lambda k:np.linalg.norm(pred-k[1]))
            yc,m=align(obj,k[2],pred,1)
            if yc is not None and m>max(30,len(obj)*.45) and abs(yc-pred[1])<.10:
                pred[1]+=.32*(yc-pred[1]);self.loop_count+=1
        if self.last is None or np.linalg.norm(pred-self.last)>.21:
            self.last=pred.copy()
            self.frames.append((obj+pred,extra+pred))
            if len(obj)>35 and not revisit:self.fixed.append((t,pred.copy(),cKDTree(obj+pred)))
            self.local=cKDTree(np.vstack([pair[0] for pair in self.frames]))
            self.dense=cKDTree(np.vstack([pair[1] for pair in self.frames]))
        self.t=t;self.p=pred;self.conf=n;self.path.append([t,*pred])
        return pred.copy(),R,rays,cloud,valid
