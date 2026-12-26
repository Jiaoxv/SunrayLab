"""No extra, early, validation, or test flight participates in training or model selection."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
from build_data import *
from policy13 import *
import torch as t
from torch import nn
t.set_num_threads(1)
seeds=[142,314,927]
modes=['full','motion','no_command','no_image','static']
grid=[(k,s) for k in (0,.25,.5,.75,1.) for s in (.5,.75,1.)]
def fit(x,h,y,mode):
    a=t.from_numpy(features(x,h,mode))
    b=t.tensor(rotate(y-x[:,240:243],x),dtype=t.float32)
    # Keep extreme localization jumps out of the nearest-neighbor residual mean.
    bounded=b.numpy()/np.maximum(1,np.linalg.norm(b.numpy(),axis=1,keepdims=True)/.25)
    w=dict(examples=a.numpy(),norm=(a*a).sum(1).numpy(),residual=bounded,commands=commands,text=TEXT)
    for seed in seeds:
        t.manual_seed(seed)
        net=nn.Sequential(nn.Linear(a.shape[1],48),nn.ReLU(),nn.Linear(48,24),nn.ReLU(),nn.Linear(24,3))
        opt=t.optim.AdamW(net.parameters(),lr=.003)
        for _ in range(60):
            for ix in t.randperm(len(a)).split(192):
                loss=nn.functional.smooth_l1_loss(net(a[ix]),b[ix],beta=.035)
                opt.zero_grad();loss.backward();opt.step()
        for i,l in enumerate(net[::2]):
            w.setdefault('w'+str(i),[]).append(l.weight.detach().numpy())
            w.setdefault('b'+str(i),[]).append(l.bias.detach().numpy())
    return {k:np.asarray(v) for k,v in w.items()}
def run():
    dev=[r for r in rows() if r['split']=='train']
    assert [r['run'] for r in dev]==RUNS[:8]
    report=dict(train=RUNS[:8],seeds=seeds,grid=grid,files={},modes={})
    for mode in modes:
        results=[];folds=[]
        for house in sorted({r['building'] for r in dev}):
            ids=[r['run'] for r in dev if r['building']!=house]
            held=[r['run'] for r in dev if r['building']==house]
            assert not set(ids)&set(held)
            x,h,y,*_=dataset(ids);xx,hh,yy,_,c=dataset(held)
            w=fit(x,h,y,mode)
            parts=components(xx,hh,w,mode)
            errors=np.stack([np.linalg.norm(adjust(xx,blend(*parts,k,s))-yy,axis=1)*100 for k,s in grid])
            results.append(errors.mean(1))
            folds.append(dict(house=house,ids=held,n=len(xx),cm=errors.mean(1).tolist(),entry=errors[:,c==commands.index('进入转角')].mean(1).tolist()))
        mean=np.mean(results,axis=0)
        idx=int(np.argmin(mean))
        report['modes'][mode]=dict(folds=folds,best=idx,mix=grid[idx],macro=float(mean[idx]))
        print(mode,grid[idx],mean[idx],[round(a[idx],2) for a in results],flush=True)
        x,h,y,*_=dataset(RUNS[:8])
        w=fit(x,h,y,mode)
        file=DIR/(mode+'.npz')
        np.savez_compressed(file,**w,mix=grid[idx])
        report['files'][mode]=sha(file)
    report['source']={p:sha(DIR/p) for p in ('fit13.py','policy13.py','build_data.py')}
    (DIR/'freeze13.json').write_text(json.dumps(report,indent=2),'utf8')
if __name__=='__main__':run()

