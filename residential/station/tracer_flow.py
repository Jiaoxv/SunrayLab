"""Offline, dimensionless 2D passive tracer. Slip wall potential flow + upwind FV."""
import numpy as np
from scipy.sparse import coo_matrix,diags
from scipy.sparse.linalg import splu,spsolve

class Flow:
    def __init__(self,outline,wind,h=.3,diff=.19,loss=.025,margin=.56):
        low,high=outline.min(0)+margin,outline.max(0)-margin
        if (low>=high).any() or h<=0 or diff<=0 or loss<=0:raise ValueError('grid')
        self.h=h
        self.org=low-7
        n,m=np.ceil((high-low+14)/h).astype(int)
        x,y=np.indices((n+1,m+1))*h+self.org[:,None,None]
        wall=(x>=low[0])&(x<=high[0])&(y>=low[1])&(y<=high[1])
        self.solid=wall[:-1,:-1]&wall[1:,1:]&wall[1:,:-1]&wall[:-1,1:]
        # A constant stream function around the obstacle gives zero normal flux.
        psi=wind[0]*(y-y.mean())-wind[1]*(x-x.mean())
        psi[wall]=0
        fixed=wall.copy()
        fixed[[0,-1],:]=True;fixed[:,[0,-1]]=True
        a=np.flatnonzero(~fixed)
        size=x.size
        L=diags([4,-1,-1,-1,-1],[0,1,-1,m+1,-m-1],shape=(size,size),format='csr')
        psi.flat[a]=spsolve(L[a][:,a],-(L[a]@psi.ravel()))
        fx=np.diff(psi,axis=1)
        fy=-np.diff(psi,axis=0)
        self.div=float(np.max(abs(np.diff(fx,axis=0)+np.diff(fy,axis=1))))
        self.u=(fx[1:]+fx[:-1])/(2*h)
        self.v=(fy[:,1:]+fy[:,:-1])/(2*h)
        cell=np.arange(n*m).reshape(n,m)
        diag=np.full((n,m),loss*h*h)
        self.removal=diag.copy()
        entries=[]
        for axis,step,flux in [(0,1,fx[1:]),(0,-1,-fx[:-1]),(1,1,fy[:,1:]),(1,-1,-fy[:,:-1])]:
            j=np.roll(cell,-step,axis=axis)
            outer=np.zeros_like(wall[:-1,:-1])
            if axis==0:outer[-1 if step==1 else 0,:]=True
            else:outer[:,-1 if step==1 else 0]=True
            valid=~self.solid & ~self.solid.ravel()[j] & ~outer
            outgoing=diff+np.maximum(flux,0.)
            diag+=outgoing*(valid|outer)
            self.removal+=outgoing*outer
            entries.append((j[valid],cell[valid],-outgoing[valid]))
        entries.append((cell.ravel(),cell.ravel(),diag.ravel()))
        i,j,v=map(np.concatenate,zip(*entries))
        self.lu=splu(coo_matrix((v,(i,j)),shape=(n*m,n*m)).tocsc())
    def index(self,p):
        a=np.floor((np.asarray(p)-self.org)/self.h).astype(int)
        return np.ravel_multi_index(a.T,self.solid.shape)
    def field(self,p):
        k=self.index(p)
        if self.solid.flat[k]:raise ValueError('source inside obstacle')
        rhs=np.zeros(self.solid.size);rhs[k]=1
        return self.lu.solve(rhs).reshape(self.solid.shape)
