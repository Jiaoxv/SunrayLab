"""Postflight RGB-D branch reconstruction from the estimated header only."""
import numpy as np
from pipe_route import read

def extract(folder,edges):
    samples=[]
    for f in sorted(folder.glob('frame_*.npz')):
        t,q=read(f)
        if len(q):samples.append(np.c_[q,np.full(len(q),t)])
    if not samples:return []
    cloud=np.vstack(samples)
    found=[]
    for j,edge in enumerate(edges):
        a,b=map(np.array,(edge['a'],edge['b']))
        line=b[:2]-a[:2];length=np.linalg.norm(line)
        if length<.5:continue
        u=line/length;normal=np.array([-u[1],u[0]])
        delta=cloud[:,:2]-a[:2]
        x=delta@u
        ok=(abs(delta@normal)<.34)&(x>.20)&(x<length-.20)&(cloud[:,2]>max(a[2],b[2])+.22)
        q=cloud[ok];v=x[ok]
        if len(q)<60:continue
        # Detect narrow peaks and demand independent vertical support.
        hist,bin_edges=np.histogram(v,np.arange(0,length+.1,.05))
        score=np.convolve(hist,np.ones(5),mode='same')
        while score.max()>=60:
            k=int(score.argmax());mid=bin_edges[k]+.025
            score[abs(bin_edges[:-1]-bin_edges[k])<.42]=0
            mask=abs(v-mid)<.22
            r=q[mask];times=np.unique(r[:,3])
            if len(times)<4 or np.ptp(r[:,2])<.6 or np.percentile(abs(v[mask]-np.median(v[mask])),90)>.16:continue
            foot=a+(b-a)*(np.median(v[mask])/length)
            z=np.floor((r[:,2]-foot[2])/.1).astype(int)
            visible=[int(i) for i in np.unique(z) if len(np.unique(r[z==i,3]))>=3]
            if len(visible)<6 or min(visible)>4:continue
            top=foot.copy();top[2]+=max(visible)*.1+.05
            found.append(dict(a=foot.tolist(),b=top.tolist(),axis='z',r=.05,hits=len(times),
                parent=j,t=float(times[-1]),method='rgbd_vertical'))
    return found
