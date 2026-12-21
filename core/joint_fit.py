"""Optional offline estimator. No source count, source positions, or strength labels as inputs."""
import numpy as np
from scipy.optimize import least_squares,nnls
from gas import sensor,plume,source

def estimate(scene,t,p,y,available):
    c=scene.c
    w=np.asarray(c['wind_xy']);sigma=c['sigma'];lag=c['tau']
    z=y-c['background']
    grid=np.linspace(0,scene.length,round(scene.length/.025)+1)
    idx=lambda a:np.clip(np.searchsorted(scene.s,a,side='right')-1,0,len(scene.l)-1)
    grid=grid[np.isin(idx(grid),available)]
    if not len(grid) or not len(t) or sigma<=0:raise ValueError('insufficient data')
    def matrix(a,d):
        v=dict(c,wind_xy=w+d[:2])
        return sensor(t,plume(p,source(scene,a),v),lag+d[2])
    def solve(a,d):
        n=len(a);j=idx(a)
        def fun(x):
            return np.r_[matrix(x[:n],x[-3:])@x[n:2*n]-z,sigma*x[-3:]/[.035,.035,.09]]
        lo=np.r_[np.maximum(a-.18,scene.s[j]),np.zeros(n),[-.055,-.055,max(-.18,.02-lag)]]
        hi=np.r_[np.minimum(a+.18,scene.s[j+1]),np.full(n,np.inf),[.055,.055,.18]]
        q=nnls(matrix(a,d),z)[0]
        return least_squares(fun,np.r_[a,q,d],bounds=(lo,hi),max_nfev=45)
    d=np.zeros(3);a=np.empty(0);res=z;cost=z@z
    for count in range(1,4):
        A=matrix(grid,d)
        scale=np.linalg.norm(A,axis=0)
        allowed=scale>max(.01,.005*scale.max())
        corr=A.T@res/np.maximum(scale,1e-12)
        for v in a:allowed &= abs(grid-v)>=.35
        candidates=[]
        if count==2:
            # Reconsider both positions jointly. Reject negative and nearly collinear pairs.
            U=A/np.maximum(scale,1e-12);h=U.T@z
            i,j=np.triu_indices(len(grid),1);r=(U.T@U)[i,j]
            b=h[j]-r*h[i];v=h[i]-r*h[j]
            valid=(grid[j]-grid[i]>=.35)&(scale[i]>.01)&(scale[j]>.01)&(r<.995)&(v>0)&(b>0)
            if valid.any():
                k=np.argmax(np.where(valid,h[i]**2+b*b/np.maximum(1-r*r,1e-9),-np.inf))
                candidates.append(grid[[i[k],j[k]]])
        if allowed.any() and corr[allowed].max()>5*sigma:
            j=np.argmax(np.where(allowed,corr,-np.inf))
            candidates.append(np.r_[a,grid[j]])
        if not candidates:break
        fits=[solve(b,d if i or count!=2 else np.zeros(3)) for i,b in enumerate(candidates)]
        fit=min(fits,key=lambda f:f.cost)
        if cost-2*fit.cost<30*sigma*sigma or min(fit.x[count:2*count])<.03:break
        cost=2*fit.cost;a=fit.x[:count];d=fit.x[-3:];res=-fit.fun[:-3]
    return dict(arcs_m=a.tolist(),estimated_tau=float(lag+d[2]),wind_correction=d[:2].tolist())
