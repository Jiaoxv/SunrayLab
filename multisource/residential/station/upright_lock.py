"""Correct along-facade drift against repeated RGB-D vertical features."""
import numpy as np
class Uprights:
    def __init__(self):
        self.bank=[]
        self.matches=0
    def update(self,t,p,R,q):
        yaw=R.as_euler('xyz')[2]
        k=round(yaw/(np.pi/2))
        if abs(yaw-k*np.pi/2)>.15 or len(q)<25:return np.zeros(3)
        n=k%2
        along=1-n
        # Remove the dominant horizontal before finding slender vertical clusters.
        z=q[:,2]+p[2]
        H,e=np.histogram(z,np.arange(1.3,4.3,.10))
        if H.max()<30:return np.zeros(3)
        q=q[(z>e[H.argmax()]+.23)&(z<5.)]
        if len(q)<18:return np.zeros(3)
        rows=q[np.argsort(q[:,along])]
        features=[]
        for g in np.split(rows,np.flatnonzero(np.diff(rows[:,along])>.09)+1):
            if len(g)<16 or np.ptp(g[:,2])<.65 or np.ptp(g[:,along])>.22 or np.ptp(g[:,n])>.22:continue
            features.append(p[:2]+np.median(g[:,:2],axis=0))
        delta=[]
        self.bank=[a for a in self.bank if t-a[0]<12]
        new=[]
        for v in features:
            matches=[a for a in self.bank if a[1]==k and np.linalg.norm(a[2]-v)<.25]
            if len(matches)==1:
                a=matches[0]
                a[0]=t
                delta.append(a[2][along]-v[along])
            elif not matches:new.append(v)
        corr=np.zeros(3)
        if delta and np.ptp(delta)<.12:
            corr[along]=np.clip(.66*np.median(delta),-.045,.045)
            self.matches+=1
        self.bank.extend([t,k,v+corr[:2]] for v in new)
        return corr
