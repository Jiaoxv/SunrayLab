"""Single-step, causal local trajectory forecast. Pure NumPy; no controller or labels from the future."""
from build_data import DIR,commands,TEXT,context
from policy12 import rotate,adjust
from functools import lru_cache
import numpy as np
def features(x,h,variant='full'):
    v=rotate(x[:,240:243],x)
    pieces=[v*3,np.abs(v)*2,np.linalg.norm(v[:,:2],axis=1,keepdims=True)*2]
    if variant!='static':
        for start in [2,6,10]:
            ok=h[:,start+3:start+4]
            past=rotate(h[:,start:start+3],x)
            pieces.extend([np.clip((past-v)*5,-1,1)*ok,ok*.28])
    if variant not in ['motion','no_command']:
        pieces.append(x[:,245:]*.36)
        if variant!='static':
            age=h[:,:1]
            pieces.extend([.35*np.exp(-age/.5),.25*age])
    if variant not in ['motion','no_image']:
        # Pool spatial structure, keep range and validity separate.
        z=x[:,:240].reshape(-1,2,3,4,2,5).mean((2,4))
        r,g,b,d,valid=z.transpose(3,0,1,2)
        dep=np.where(valid>.1,d/valid.clip(.1),1.)
        pieces.append(.20*np.stack([valid,dep,r-b,g-b],3).reshape(len(x),-1))
    return np.column_stack(pieces).astype('f')
def mlp(a,weights):
    output=[]
    for j in range(len(weights['w0'])):
        z=a
        for i in range(3):
            z=z@weights['w'+str(i)][j].T+weights['b'+str(i)][j]
            if i<2:z=np.maximum(z,0)
        output.append(z)
    return np.mean(output,axis=0)
def neighbors(a,w):
    # Similarity uses observed features only. Exclude flight ID, pose, absolute time.
    train=w['examples'];norm=w['norm'];target=w['residual']
    out=[];distance=[]
    for i in range(0,len(a),128):
        v=a[i:i+128]
        d2=np.maximum(0,(v*v).sum(1,keepdims=True)+norm-2*(v@train.T))
        ids=np.argpartition(d2,11,axis=1)[:,:12]
        d=np.take_along_axis(d2,ids,axis=1)
        weights=1/(.02+d)
        out.append((weights[:,:,None]*target[ids]).sum(1)/weights.sum(1,keepdims=True))
        distance.append(np.sqrt(d.mean(1)))
    return np.vstack(out),np.concatenate(distance)
def components(x,h,w,variant):
    a=features(x,h,variant)
    local,dist=neighbors(a,w)
    return mlp(a,w),local,dist
def blend(net,local,dist,k,scale):
    correction=net*(1-k)+local*k
    return correction*(scale/np.maximum(1.,dist/.85))[:,None]
def forecast13(x,h,w,variant='full'):
    if not np.isfinite(x).all() or not np.isfinite(h).all():raise ValueError('invalid observations')
    parts=components(x,h,w,variant)
    return adjust(x,blend(*parts,*w['mix']))
@lru_cache(None)
def load13():
    with np.load(DIR/'full.npz',allow_pickle=False) as f:
        assert list(f['commands'])==commands and np.array_equal(f['text'],TEXT)
        return dict(f)
def infer(u,cmd,h):
    if cmd not in commands:raise ValueError('unsupported command')
    x=np.r_[u,TEXT[commands.index(cmd)]].astype('f')[None,:]
    return forecast13(x,np.asarray(h,dtype='f')[None,:],load13())[0]

