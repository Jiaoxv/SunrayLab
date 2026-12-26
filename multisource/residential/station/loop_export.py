"""Offline replay of a continuous inspection; no stitching or simulator poses."""
import sys,json
from pathlib import Path
import numpy as np
from server import Feed
from branches import observations
from scipy.signal import find_peaks
from scipy.spatial.transform import Rotation

def lines_from_color(folder):
    observations_by_side={s:[] for s in ['west','north','east']}
    for k,t,p,q in observations(folder):
        if len(q)<35:continue
        forward=np.median(q[:,:2],axis=0)-p[:2]
        axis=np.argmax(abs(forward))
        if axis==1 and forward[1]<0:side='north'
        elif axis==0:side='west' if forward[0]>0 else 'east'
        else:continue
        observations_by_side[side].append(np.c_[q,np.full(len(q),t)])
    lines=[]
    for side,groups in observations_by_side.items():
        if not groups:continue
        a=np.vstack(groups)
        # Select the best supported horizontal line using height and transverse distance.
        axis=1 if side=='north' else 0
        longitudinal=1-axis
        x,y,z,t=a[:,axis],a[:,longitudinal],a[:,2],a[:,3]
        hist,edges,levels=np.histogram2d(x,z,bins=[np.arange(-5,40,.16),np.arange(.4,6,.12)])
        i,j=np.unravel_index(hist.argmax(),hist.shape)
        hit=(abs(x-edges[i]-.08)<.22)&(abs(z-levels[j]-.06)<.14)
        if hit.sum()<120:continue
        h=np.median(z[hit]);u=np.median(x[hit])
        hit=(abs(x-u)<.25)&(abs(z-h)<.12)
        def spans(mask,v,kind,point):
            vals=v[mask];times=t[mask]
            if len(vals)<80:return
            step=.08;bins=np.floor(vals/step).astype(int)
            seen={}
            for b,stamp in zip(bins,times):
                seen.setdefault(b,set()).add(stamp)
            runs=sorted(b for b,s in seen.items() if len(s)>=3)
            for run in np.split(runs,np.where(np.diff(runs)>1)[0]+1):
                if len(run)<6:continue
                obs=[[float((b-run[0])*step),float(sorted(seen[b])[2])] for b in run]
                lines.append(dict(axis=kind,a=point(float(run[0]*step)),b=point(float(run[-1]*step)),
                             hits=len(np.unique(times)),r=.04,t=min(e[1] for e in obs),observed=obs,side=side))
        def point(d,k):
            pt=[u,d,k] if axis==0 else [d,u,k]
            return list(map(float,pt))
        spans(hit,y,'x' if axis==1 else 'y',lambda s:point(s,h))
        if side=='north':continue
        mask=(abs(x-u)<.22)&(abs(z-h)>.14)
        counts,grid=np.histogram(y[mask],np.arange(-6,26,.09))
        for peak in find_peaks(counts,distance=6,height=120)[0]:
            v=grid[peak]+.045
            sel=mask&(abs(y-v)<.145)
            med=np.median(y[sel])
            spans(sel,z,'z',lambda s:point(med,s))
    return lines

if __name__=='__main__':
    f=Path(sys.argv[1]);dest=Path(sys.argv[2])
    feed=Feed(f);feed.update()
    feed.details.update(side='loop',segments=lines_from_color(f))
    feed.write_output(dest)
