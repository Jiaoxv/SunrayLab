"""Optional offline estimator. No source count, source positions, or strength labels as inputs."""
import numpy as np
from scipy.optimize import least_squares,nnls
from gas import sensor,plume,source

def estimate(scene,t,p,y,available,wind_samples=None,resolve_peaks=False,wind_std=.035):
    c=scene.c
    w=np.asarray(c['wind_xy']);sigma=c['sigma'];lag=c['tau']
    z=y-c['background']
    grid=np.linspace(0,scene.length,round(scene.length/.025)+1)
    idx=lambda a:np.clip(np.searchsorted(scene.s,a,side='right')-1,0,len(scene.l)-1)
    grid=grid[np.isin(idx(grid),available)]
    if not len(grid) or not len(t) or sigma<=0:raise ValueError('insufficient data')
    def matrix(a,d):
        src=source(scene,a)
        if wind_samples is None:
            raw=plume(p,src,dict(c,wind_xy=w+d[:2]))
        else:
            raw=changing_wind(p,src,wind_samples+d[:2],c)
        return sensor(t,raw,lag+d[2])
    def solve(a,d):
        n=len(a);j=idx(a)
        def fun(x):
            return np.r_[matrix(x[:n],x[-3:])@x[n:2*n]-z,sigma*x[-3:]/[wind_std,wind_std,.09]]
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
        if resolve_peaks and count>=2:
            # Also seed all sources together. A prior two-source solution may
            # have merged two adjacent peaks, corrupting a greedy third step.
            idx2=np.flatnonzero(scale>.01)[::2]
            if len(idx2):
                coarse=A[:,idx2]
                penalties=.003*np.eye(len(idx2))
                weight=nnls(np.vstack((coarse,penalties)),np.r_[z,np.zeros(len(idx2))])[0]
                pool=[]
                for j in np.argsort(-weight):
                    if weight[j]<.035:break
                    if all(abs(grid[idx2[j]]-old)>.32 for old in pool):
                        pool.append(grid[idx2[j]])
                    if len(pool)==count:
                        candidates.append(np.array(pool))
                        break
        if not candidates:break
        fits=[solve(b,d if i or count!=2 else np.zeros(3)) for i,b in enumerate(candidates)]
        fit=min(fits,key=lambda f:f.cost)
        if resolve_peaks and count>1:
            positions=np.sort(fit.x[:count]); amps=fit.x[count:2*count]
            if min(np.diff(positions))<.30 or min(amps)<.10*max(amps):break
        if cost-2*fit.cost<30*sigma*sigma or min(fit.x[count:2*count])<.03:break
        cost=2*fit.cost;a=fit.x[:count];d=fit.x[-3:];res=-fit.fun[:-3]
    return dict(arcs_m=a.tolist(),estimated_tau=float(lag+d[2]),wind_correction=d[:2].tolist())

def changing_wind(x,src,w,c):
    # One local wind observation per sample. A sequence of steady plumes, not CFD.
    speed=np.linalg.norm(w,axis=1)[:,None]
    if np.any(speed<.05):raise ValueError('wind outside model')
    ex,ey=(w/speed).T
    def field(s):
        dx=x[:,None,0]-s[:,0];dy=x[:,None,1]-s[:,1]
        a=dx*ex[:,None]+dy*ey[:,None];b=dy*ex[:,None]-dx*ey[:,None]
        sy=.135+.23*np.maximum(a,0);sz=.19+.35*np.maximum(a,0)
        h=x[:,None,2];h0=s[:,2]
        return (a>0)*np.exp(-.5*(b/sy)**2)*(np.exp(-.5*((h-h0)/sz)**2)+np.exp(-.5*((h+h0)/sz)**2))/(2*np.pi*speed*sy*sz)
    if not c['reflection']:return field(src)
    reflected=src.copy();reflected[:,1]=2*c['wall_y']-reflected[:,1]
    return field(src)+c['reflection']*field(reflected)
