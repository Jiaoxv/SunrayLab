"""Dimensionless teaching simulator and independent inverse fit. Not a gas detector."""
import numpy as np
from scipy.optimize import least_squares,nnls
from scipy.signal import lfilter
from scene import project
def plume(x,src,c):
    # unit source at specified xyz, mean wind advects toward wind_xy
    v=np.asarray(c["wind_xy"],float);speed=np.linalg.norm(v)
    if speed<.05 or not np.isfinite(speed):raise ValueError("wind outside model")
    e=v/speed
    def direct(s):
        d=x[:,None,:2]-s[:,:2]
        a=d@e; b=d@np.array([-e[1],e[0]])
        sy=.135+.23*np.maximum(a,0);sz=.19+.35*np.maximum(a,0)
        h=x[:,None,2];h0=s[:,2]
        return (a>0)*np.exp(-.5*(b/sy)**2)*(np.exp(-.5*((h-h0)/sz)**2)+np.exp(-.5*((h+h0)/sz)**2))/(2*np.pi*speed*sy*sz)
    src=np.asarray(src).reshape(-1,3)
    mirror=src.copy();mirror[:,1]=2*c['wall_y']-mirror[:,1]
    return direct(src)+c['reflection']*direct(mirror)
def sensor(t,raw,tau):
    if tau<=0:return raw.copy()
    dt=np.diff(t)
    if np.allclose(dt,dt[0],atol=1e-7):
        b=np.exp(-dt[0]/tau)
        return lfilter([1-b],[1,-b],raw,axis=0)
    out=np.zeros_like(raw,dtype=float);out[0]=raw[0]*(1-np.exp(-dt[0]/tau))
    for i in range(1,len(t)):
        out[i]=out[i-1]+(-np.expm1(-dt[i-1]/tau))*(raw[i]-out[i-1])
    return out
def source(scene,s):
    return np.column_stack([scene.at(np.atleast_1d(s)),np.full(np.size(s),scene.c["pipe_radius"])])
def simulate(scene,t,x,rng,arcs,q):
    c=scene.c
    raw=plume(x,source(scene,arcs),c)@np.asarray(q)
    y=c['background']+sensor(t,raw,c['tau'])+rng.normal(0,c['sigma'],len(t))
    return np.maximum(0,y)
def inverse(scene,t,x,y,available=None,max_sources=3,refine_wind=True):
    # Unknown number and positions. Add one source at a time with positive amplitude.
    c=scene.c;grid=np.linspace(0,scene.length,int(np.ceil(scene.length/.025))+1)
    if available is not None:
        seg=np.clip(np.searchsorted(scene.s,grid,side='right')-1,0,len(scene.l)-1)
        grid=grid[np.isin(seg,available)]
    if len(t)<8 or len(grid)==0:raise ValueError("too few data or no verified segments")
    wind=np.array(c['wind_xy'])
    change=np.zeros(2)
    def response(arcs,delta):
        z=dict(c,wind_xy=wind+delta)
        return sensor(t,plume(x,source(scene,arcs),z),c['tau'])
    A=response(grid,change);norm=np.linalg.norm(A,axis=0)
    ok=norm>max(.01,norm.max()*.005)
    y0=y-c['background'];res=y0.copy();arcs=[];q=[]
    for _ in range(max_sources):
        corr=np.where(ok,A.T@res/np.maximum(norm,1e-12),-np.inf)
        for a in arcs:corr[abs(grid-a)<.35]=-np.inf
        j=np.argmax(corr)
        if corr[j]<5*c['sigma']:break
        init=np.r_[arcs,grid[j]];n=len(init)
        coef=nnls(response(init,change),y0)[0]
        def fun(p):
            penalty=p[-2:]*c['sigma']/.018
            return np.r_[response(p[:n],p[-2:])@p[n:n*2]-y0,penalty]
        lower=np.maximum(init-.15,0.);upper=np.minimum(init+.15,scene.length)
        if available is not None:
            ix=np.clip(np.searchsorted(scene.s,init,side='right')-1,0,len(scene.l)-1)
            lower=np.maximum(lower,scene.s[ix]);upper=np.minimum(upper,scene.s[ix+1])
        width=min(.055,(np.linalg.norm(wind)-.051)/2) if refine_wind else 1e-12
        if width<=0:raise ValueError('insufficient wind')
        fit=least_squares(fun,np.r_[init,coef,change],bounds=(np.r_[lower,np.zeros(n),-width,-width],np.r_[upper,np.full(n,np.inf),width,width]),max_nfev=70)
        if np.sum(res**2)-np.sum(fit.fun**2)<25*c['sigma']**2 or min(fit.x[n:n*2])<.03:break
        res=-fit.fun[:-2];arcs=fit.x[:n];q=fit.x[n:n*2];change=fit.x[-2:]
        A=response(grid,change);norm=np.linalg.norm(A,axis=0)
    return dict(wind_correction=change.tolist(),arcs_m=list(arcs),strength=list(q),points=source(scene,arcs).tolist() if len(arcs) else [],
                rmse=float(np.sqrt(np.mean(res**2))),prediction=(y-res).tolist())
def evaluate(scene,fit,truth,tolerance=.25):
    from scipy.optimize import linear_sum_assignment
    D=np.abs(np.array(fit['arcs_m'])[:,None]-np.array(truth))
    ii,jj=linear_sum_assignment(np.where(D<=tolerance,D,1e5))
    err=D[ii,jj];err=err[err<=tolerance]
    return dict(truth=len(truth),found=len(fit['arcs_m']),tp=len(err),fp=len(fit['arcs_m'])-len(err),fn=len(truth)-len(err),
                errors_m=err.tolist())

