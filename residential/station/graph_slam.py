"""Station-side planar pose graph for recorded, levelled LiDAR + RGB-D submaps."""
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import lsqr
from slam import pixels,EXTRINSIC

def features(f):
    d=f['depth'][::3,::3]
    mask=(d>.4)&(d<8)
    rays=pixels(*f['depth'].shape)[::3,::3][mask]*d[mask,None]+EXTRINSIC
    R=Rotation.from_quat(f['rotation'])
    q=np.vstack([R.apply(f['scan']),R.apply(rays)+f['velocity']*(float(f['td'])-float(f['t']))])
    q=q[(np.linalg.norm(q,axis=1)<10)&(q[:,2]+f['p'][2]>.32)]
    if len(q)<40:return None
    q=q[np.unique(np.floor(q/.105).astype(int),axis=0,return_index=True)[1]]
    if len(q)<20:return None
    tree=cKDTree(q)
    dist,j=tree.query(q,k=10)
    v=q[j]-q[j].mean(axis=1,keepdims=True)
    vals,vec=np.linalg.eigh(v.transpose(0,2,1)@v/10)
    n=vec[:,:,0]
    ok=(vals[:,0]<.0008)&(vals[:,1]>.003)&(abs(n[:,2])<.3)&(dist[:,-1]<.66)
    if ok.sum()<25:return None
    return cKDTree(q[ok]+f['p']),n[ok]

def register(a,b):
    ref,norm=a
    cloud,n=b
    pts=cloud.data
    offset=np.zeros(2)
    for radius in (.28,.17,.105):
        dist,k=ref.query(pts,distance_upper_bound=radius)
        i=np.flatnonzero(dist<radius)
        i=i[abs((norm[k[i]]*n[i]).sum(axis=1))>.97]
        if len(i)<30:return None
        N=norm[k[i]]
        z=((ref.data[k[i]]-pts[i])*N).sum(axis=1)
        w=np.minimum(1,.024/np.maximum(abs(z),1e-8))
        A=N[:,:2]
        H=(A.T*w)@A
        vals,U=np.linalg.eigh(H)
        delta=np.linalg.solve(H+np.eye(2)*2,A.T@(z*w))
        offset+=delta
        if np.linalg.norm(offset)>.31:return None
        pts=cloud.data+np.r_[offset,0.]
    return [(u,float(u@offset),float(min(1.,np.sqrt(v/120)))) for v,u in zip(vals,U.T) if v>12]

def submaps(folder):
    nodes=[]
    for path in sorted(folder.glob('frame_*.npz')):
        with np.load(path) as f:
            p=f['p'];t=float(f['t'])
            if nodes and np.linalg.norm(p-nodes[-1][1])<.58 and t-nodes[-1][0]<6:continue
            pair=features(f)
            if pair:nodes.append((t,p,pair))
    return nodes

def links(nodes):
    p=np.array([a[1] for a in nodes])
    for i,(t,_,cloud) in enumerate(nodes):
        dist=np.linalg.norm(p[:i]-p[i],axis=1)
        candidates=list(range(max(i-2,0),i))
        for j in np.argsort(dist):
            if dist[j]>3.5 or len(candidates)>=5:break
            if t-nodes[j][0]>15 and all(abs(k-j)>2 for k in candidates):candidates.append(int(j))
        for j in candidates:
            for u,value,w in register(nodes[j][2],cloud) or []:
                yield j,i,u,value,w

def solve(n,edges):
    rows=[];cols=[];data=[];rhs=[]
    def add(items,y,w):
        for j,u in items:
            for k in range(2):
                rows.append(len(rhs));cols.append(2*j+k);data.append(w*u[k])
        rhs.append(y*w)
    for i in range(n):
        for u in np.eye(2):
            add([(i,u)],0,30 if i==0 else .40)
            if i:add([(i,u),(i-1,-u)],0,.29)
    for j,i,u,y,w in edges:add([(j,-u),(i,u)],y,w)
    M=coo_matrix((data,(rows,cols)),shape=(len(rhs),2*n)).tocsr()
    r=np.array(rhs)
    w=np.ones(len(r))
    for _ in range(3):
        fit=lsqr(M.multiply(w[:,None]),r*w,atol=1e-7,btol=1e-7,iter_lim=450)[0]
        w=np.sqrt(np.minimum(1,.018/np.maximum(abs(M@fit-r),1e-8)))
    return fit.reshape(n,2)

def run(folder,dest):
    nodes=submaps(folder)
    if len(nodes)<3:raise ValueError('not enough scans')
    edges=list(links(nodes))
    dest.mkdir(exist_ok=True,parents=True)
    np.savetxt(dest/"links.csv",[[j,i,*u,y,w] for j,i,u,y,w in edges],delimiter=",")
    if not edges:raise ValueError('no registration constraints')
    times=np.array([a[0] for a in nodes])
    finish(folder,dest,times,edges)
    print(folder.name,len(nodes),len(edges),flush=True)

def finish(folder,dest,times,edges):
    correction=solve(len(times),edges)
    correction-=correction[0].copy()
    f=np.loadtxt(folder/'fusion.csv',delimiter=',',skiprows=1)[:,:4]
    f[:,1:3]+=np.stack([np.interp(f[:,0],times,a) for a in correction.T],axis=1)
    dest.mkdir(exist_ok=True,parents=True)
    np.savetxt(dest/'trajectory.csv',f,delimiter=',',header='t,x,y,z')
    np.savetxt(dest/'offsets.csv',np.c_[times,correction],delimiter=',',header='t,dx,dy')
if __name__=='__main__':
    import sys
    run(*map(Path,sys.argv[1:]))
