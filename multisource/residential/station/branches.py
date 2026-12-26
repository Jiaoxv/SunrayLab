"""RGB-D observations in the local flight frame. No design geometry input."""
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from slam import EXTRINSIC,pixels
from features import features,header

def observations(folder):
    grids={}
    for k,path in enumerate(sorted(folder.glob('frame_*.npz'))):
        with np.load(path) as f:
            rgb=f['rgb'];d=f['depth'];p=f['p'];t=float(f['t'])
            if not len(rgb):continue
            r,g,b=rgb.astype(float).transpose(2,0,1)
            ok=(r>60)&(r>1.42*g)&(g>2*b)&(g>18)&(d>.25)&(d<8)
            if d.shape not in grids:grids[d.shape]=pixels(*d.shape)
            q=grids[d.shape][ok]*d[ok,None]+EXTRINSIC
            if len(q):
                pos=p+f['velocity']*(float(f['td'])-t)
                yield k,t,pos,Rotation.from_quat(f['rotation']).apply(q)+pos

def optimize(cloud,lines):
    """Sparse lateral pose graph. Factor repeated observations of the same upright."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.linalg import lsqr
    ups=[g for g in lines if g['axis']=='z' and g['b'][2]-g['a'][2]>1.]
    n=max(k for k,_,_,_ in cloud)+1
    ii=[];jj=[];vv=[];rhs=[];hits=[]
    def edge(i,j,v,w):
        ii.extend([len(rhs)]*2);jj.extend([i,j]);vv.extend([w,-w]);rhs.append(w*v)
    for k in range(1,n):edge(k,k-1,0.,1.)
    for k,t,p,q in cloud:
        for j,g in enumerate(ups):
            x,y,z=g['a'];r=g['r']
            a=q[(abs(q[:,0]-x)<r+.02)&(abs(q[:,1]-y)<.165)&(q[:,2]>z+.15)&(q[:,2]<g['b'][2]-.1)]
            if len(a)<22 or np.ptp(a[:,2])<.45:continue
            # Robust circle centre, reconstructed from the visible near arc.
            u=a[:,0]-x;v=a[:,1]-y
            c=np.median(v)+r*(y-p[1])/np.linalg.norm([x-p[0],y-p[1]])
            for _ in range(6):
                dy=v-c;rad=np.hypot(u,dy)+1e-8
                diff=rad-r;D=dy/rad
                w=1/(1+(diff/.012)**2)
                c+=np.clip(np.sum(D*w*diff)/(np.sum(w*D**2)+1e-6),-.02,.02)
            if abs(c)>.12 or np.median(abs(diff))>.016:continue
            edge(n+j,k,c,.8);hits.append((k,j,c))
    if not hits:return {},{},{}
    A=coo_matrix((vv,(ii,jj)),shape=(len(rhs),n+len(ups))).tocsr()
    weights=np.ones(len(rhs))
    for _ in range(4):
        sol=lsqr(A.multiply(weights[:,None]),np.array(rhs)*weights,atol=1e-9,btol=1e-9)[0]
        sol-=sol[0]
        weights[n-1:]=1/np.sqrt(1+((A@sol-rhs)[n-1:]/.015)**2)
    if np.max(abs(sol))>.32:raise ValueError('unreliable association')
    shifts={g['a'][1]:float(sol[n+j]) for j,g in enumerate(ups)}
    errors=np.array([sol[n+j]-sol[k]-c for k,j,c in hits])
    return dict(enumerate(sol[:n])),shifts,dict(factors=len(hits),before=float(np.std([c for k,j,c in hits])),after=float(np.std(errors)),max_shift=float(np.max(abs(sol))))

def detect(cloud,lines,dx,shifts):
    from scipy.signal import find_peaks
    from scipy.optimize import least_squares
    if not cloud:return []
    allpts=np.vstack([np.c_[q+[0,dx.get(k,0),0],np.full(len(q),t)] for k,t,p,q in cloud])
    result=[];samples=[]
    for g in lines:
        if g['axis']!='z':continue
        x,y,z=g['a'];y+=shifts.get(y,0)
        a=allpts[(allpts[:,0]>x+.09)&(allpts[:,0]<x+1.1)&(abs(allpts[:,1]-y)<.12)&
                 (allpts[:,2]>z+.15)&(allpts[:,2]<g['b'][2]+.13)]
        if len(a)<50:continue
        h,edges=np.histogram(a[:,2],np.arange(0,12,.04))
        for j in find_peaks(h,height=18,distance=5)[0]:
            mid=edges[j]+.02
            u=a[abs(a[:,2]-mid)<.085]
            if len(np.unique(u[:,3]))<4 or np.ptp(u[:,0])<.25:continue
            def residual(v):return np.hypot(u[:,1]-v[0],u[:,2]-v[1])-v[2]
            v=least_squares(residual,[y,mid,.04],loss='soft_l1',f_scale=.008,
                bounds=([y-.065,mid-.075,.015],[y+.065,mid+.075,.085])).x
            u=u[abs(residual(v))<.016]
            if len(u)<45 or np.unique(u[:,3]).size<4:continue
            spans=[]
            for s in np.arange(.1,1.1,.04):
                seen=np.unique(u[abs(u[:,0]-x-s)<.035,3])
                if len(seen)>=2:spans.append([round(float(s),3),float(seen[1])])
                elif s>.18 and (not spans or s-spans[-1][0]>.09):break
            if len(spans)<7:continue
            start=spans[0][0];end=spans[-1][0]
            if end-start<.25:continue
            samples.append(u)
            result.append(dict(axis='x',a=[x+start,*v[:2]],b=[x+end,*v[:2]],r=float(v[2]),
                t=float(np.unique(u[:,3])[3]),hits=len(np.unique(u[:,3])),observed=[[s-start,t] for s,t in spans]))
    # Partially occluded arcs can have unbounded fitted radius. Refit those
    # centres with the median radius of well-supported peers on this facade.
    peers=[g['r'] for g in result if .016<g['r']<.084 and g['hits']>=6]
    if len(peers)>=5:
        radius=float(np.median(peers))
        for g,u in zip(result,samples):
            if abs(g['r']-radius)<radius*.45:continue
            def residual2(v):return np.hypot(u[:,1]-v[0],u[:,2]-v[1])-radius
            v=least_squares(residual2,g['a'][1:],loss='soft_l1',f_scale=.006).x
            if np.median(abs(residual2(v)))<.010:
                g.update(r=radius,pooled=True)
                g['a'][1:]=v;g['b'][1:]=v
    return result

def refine(folder):
    lines=features(folder/'tracks.csv')
    cloud=list(observations(folder))
    dx,shifts,stats=optimize(cloud,lines)
    taps=detect(cloud,lines,dx,shifts)
    def interp(y):
        keys=sorted(shifts)
        return float(np.interp(y,keys,[shifts[k] for k in keys])) if keys else 0.
    for g in lines:
        for pos in (g['a'],g['b']):pos[1]+=interp(pos[1])
        if g['axis']=='y':
            for v in g['observed']:
                v[0]+=interp(g['a'][1]+v[0])-interp(g['a'][1])
    stats.update(branches=len(taps))
    return lines+taps,dx,stats,interp
