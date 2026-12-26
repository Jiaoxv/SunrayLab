"""Read-only NumPy inference. Input comes from the original RGB-D encoder."""
from pathlib import Path
from functools import lru_cache
import numpy as np
WEIGHTS=Path(__file__).with_name('candidate.npz')
def rotate(v,x,inverse=False):
    s,c=x[:,243],x[:,244]
    h=np.hypot(s,c).clip(.0001)
    s,c=s/h,c/h
    if inverse:s=-s
    return np.column_stack([v[:,0]*c+v[:,1]*s,v[:,1]*c-v[:,0]*s,v[:,2]])
def design(x,mode):
    v=rotate(x[:,240:243],x)
    speed=np.linalg.norm(v[:,:2],axis=1,keepdims=True)
    pieces=[v*3,speed*3,np.abs(v)*3]
    if mode in ('full','no_image'):
        pieces.append(x[:,245:]*.55)
    if mode in ('full','no_command'):
        # 4 x 2 depth zones: occupancy, valid-depth mean and chromatic contrast.
        zones=x[:,:240].reshape(-1,2,3,4,2,5).mean((2,4))
        r,g,b,d,ok=zones.transpose(3,0,1,2)
        depth=np.where(ok>.1,d/ok.clip(.1),1.)
        pieces.append(.45*np.stack([ok,depth,r-b,g-b],axis=3).reshape(len(x),-1))
    return np.column_stack(pieces).astype('f')
def apply(x,w,mode):
    a=design(x,mode)
    for layer in range(3):
        a=a@w['w'+str(layer)].T+w['b'+str(layer)]
        if layer<2:a=np.maximum(a,0)
    return a
def adjust(x,delta):
    # Cap correction to 20 cm per 1-second forecast; not a flight safety constraint.
    delta=delta/np.maximum(1,np.linalg.norm(delta,axis=1,keepdims=True)/.20)
    return x[:,240:243]+rotate(delta,x,True)
@lru_cache(None)
def load12():
    with np.load(WEIGHTS,allow_pickle=False) as z:return dict(z)
def forecast(x):
    w=load12()
    if x.ndim!=2 or x.shape[1]!=245+w['text'].shape[1] or not np.isfinite(x).all():raise ValueError('bad features')
    ds=[apply(x,{k:w[k][i] for k in ('w0','w1','w2','b0','b1','b2')},'full') for i in range(len(w['w0']))]
    return adjust(x,np.mean(ds,axis=0)*float(w['scale']))
def predict12(u):
    text=load12()['text']
    return forecast(np.column_stack([np.tile(u,(len(text),1)),text]).astype('f'))

