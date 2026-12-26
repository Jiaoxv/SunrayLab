"""Geometric constraints for a flat, known facade and one transient pole."""
import numpy as np

def elevation(a,predicted):
    # Locate a dense downward return mode independently of inertial drift.
    q=a[(a[:,2]<-.008)&(np.linalg.norm(a[:,:2],axis=1)<7)]
    if len(q)<70:return np.nan
    hist,edges=np.histogram(-q[:,2],bins=np.arange(0,8.1,.045))
    k=np.argmax(np.convolve(hist,[1,1,1],mode='same'))
    center=edges[k]+.0225
    if abs(predicted-center)>.55 and predicted>1.2:
        center=predicted
    b=q[abs(q[:,2]+center)<.17]
    for gate in (.055,.028,.018):
        if len(b)<65:return np.nan
        plane=np.c_[b[:,:2],np.ones(len(b))]
        coef=np.linalg.lstsq(plane,b[:,2],rcond=None)[0]
        b=b[abs(plane@coef-b[:,2])<gate]
    if len(b)<60 or np.linalg.norm(coef[:2])>.12 or -coef[2]<.012:return np.nan
    return float(-coef[2])

def detect_pole(a):
    band=a[(a[:,0]<-1.7)&(a[:,0]>-4.95)&(a[:,1]>-7.9)&(a[:,1]<-.6)&(a[:,2]>.4)&(a[:,2]<4.8)]
    if len(band)<9 or np.ptp(band[:,2])<.25:return None
    xy=band[:,:2]
    center=np.linalg.lstsq(np.c_[2*xy,np.ones(len(xy))],(xy**2).sum(1),rcond=None)[0][:2]
    radii=np.linalg.norm(xy-center,axis=1)
    if .12<radii.mean()<.28 and radii.std()<.035:return center
    return None

def clearance(x,y,c):
    d=y[:2]-x[:2]
    u=np.clip((c-x[:2])@d/max(1e-10,d@d),0,1)
    return np.linalg.norm(x[:2]+d*u-c)

def detour(x,g,c):
    if c is None or clearance(x,g,c)>1.:return [g]
    # Remain on the street side of the obstacle, keeping the wall in view.
    lane=min(-4.28,c[0]-1.28)
    points=[np.array([lane,x[1],g[2]]),np.array([lane,g[1],g[2]])]
    if min(clearance(a,b,c) for a,b in zip([x]+points,points+[g]))<.92:
        raise ValueError('no screened corridor')
    return points+[g]


