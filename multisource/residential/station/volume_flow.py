"""Simulation-only steady 3D slip flow and dimensionless passive tracer."""
import json
from pathlib import Path
import numpy as np
from scipy.sparse import coo_matrix,diags
from scipy.sparse.linalg import cg,bicgstab
from scipy.ndimage import map_coordinates

def solve(span,center,source,wind,h=.45,diff=.14,loss=.03):
    span=np.asarray(span,float);wind=np.asarray(wind,float)
    if min(span)<=0 or min(diff,loss,h)<=0 or wind.shape!=(2,):raise ValueError('invalid grid or coefficients')
    shape=np.ceil((span+[12,12,4])/h).astype(int)
    origin=np.r_[center-np.array(shape[:2])*h/2,0.]
    xyz=np.indices(shape).reshape(3,-1).T*h+origin+h/2
    solid=(abs(xyz[:,0]-center[0])<span[0]/2)&(abs(xyz[:,1]-center[1])<span[1]/2)&(xyz[:,2]<span[2])
    n=len(xyz);ids=np.arange(n).reshape(shape)
    pairs=[];bounds=[]
    for k in range(3):
        a=np.moveaxis(ids,k,0)
        i,j=a[:-1].ravel(),a[1:].ravel()
        ok=~(solid[i]|solid[j])
        pairs.append((i[ok],j[ok]))
        if k<2:
            for s in (-1,1):bounds.append((a[0 if s<0 else -1].ravel(),s*wind[k]))
    i,j=map(np.concatenate,zip(*pairs))
    def matrix(a,b,x):return coo_matrix((x,(a,b)),shape=(n,n)).tocsr()
    L=matrix(np.r_[i,j],np.r_[j,i],-np.ones(2*len(i)))
    diag=-L@np.ones(n);diag[solid]=1
    rhs=np.zeros(n)
    for idx,u in bounds:
        diag[idx]+=2
        rhs[idx]+=2*(xyz[idx,:2]@wind+u*h/2)
    L+=diags(diag)
    phi,code=cg(L,rhs,x0=(xyz[:,:2]@wind)*(~solid),tol=1e-10,maxiter=900)
    if code:raise RuntimeError('potential did not converge')
    flux=(phi[j]-phi[i])*h
    balance=np.bincount(i,flux,n)-np.bincount(j,flux,n)
    removal=np.full(n,loss*h**3)
    for idx,u in bounds:
        q=(xyz[idx,:2]@wind+u*h/2-phi[idx])*2*h
        balance[idx]+=q
        removal[idx]+=np.maximum(q,0)+2*h*diff
    # Upwind advection, centered diffusion, impermeable ground, lid and walls.
    a=diff*h+np.maximum(0,flux);b=diff*h+np.maximum(0,-flux)
    A=matrix(np.r_[j,i],np.r_[i,j],-np.r_[a,b])+diags(removal+np.bincount(i,a,n)+np.bincount(j,b,n))
    rhs=np.exp(-.5*np.sum((xyz-source)**2,axis=1)/.24**2)
    rhs[solid]=0
    if rhs.sum()<1e-8:raise ValueError('source outside fluid')
    rhs/=rhs.sum()
    c,code=bicgstab(A,rhs,tol=1e-10,maxiter=800)
    if code or c.min() < -1e-7:raise RuntimeError('transport did not converge')
    return dict(c=c.reshape(shape),origin=origin,h=h,divergence=float(abs(balance).max()/h**3),
        mass_error=float(abs(removal@c-1)),solid=solid.reshape(shape),source=np.asarray(source),wind=wind)

def sample(grid,p):
    return map_coordinates(grid['c'],((np.atleast_2d(p)-grid['origin'])/grid['h']-.5).T,order=1,mode='constant')

def fixture(d,edge='rise1_0',ratio=.44,wind=(0.,1.),h=.45):
    f=json.loads((d/'fixture.json').read_text())
    lo,hi=json.loads(Path(__file__).with_name('house_sizes.json').read_text())[f['asset']]
    e=next(e for e in f['edges'] if e['id']==edge)
    src=np.array(e['a'])+ratio*np.subtract(e['b'],e['a'])-f['pad']
    return solve(np.subtract(hi,lo),-np.array(f['pad'][:2]),src,wind,h)
