"""Run from station directory. Rebuild the exported CPU model from flight logs."""
from vla_policy import *
import torch as t
import csv,json,copy
from torch import nn
ROOT=Path(__file__).resolve().parent
t.manual_seed(142)
t.set_num_threads(4)
dev='cuda' if t.cuda.is_available() else 'cpu'
runs=['mNguoCnr','rKA92NU6','GjLpEYoQ','o5xc7mYf','IUsmoiPG','Atzm29Bz','jqgDoyFG','awyIHwD0','XpbUiJ4H','k6lOa7AI']
def dataset(name):
    import os; d=Path(os.getenv('VLA_DATA',ROOT/'results'))/('fleet-'+name)
    rows=list(csv.DictReader((d/'flight.csv').open()))
    ts=np.array([float(r['t']) for r in rows])
    pos=np.array([[float(r[k]) for k in 'xyz'] for r in rows])
    assert np.all(np.diff(ts)>=0)
    out=[]
    for path in sorted(d.glob('frame_*.npz')):
        with np.load(path) as f:
            a=float(f['t'])
            i=ts.searchsorted(a,side='right')-1
            j=ts.searchsorted(a+1)
            if i<0 or j>=len(ts) or max(np.diff(ts[i:j+1]))>.35:continue
            cmd=TASKS.get(rows[i]['label'])
            if not cmd:continue
            u=encode(f['rgb'],f['depth'],f['velocity'],f['rotation'])
            if u is None:continue
            y=[np.interp(a+1,ts,c)-np.interp(a,ts,c) for c in pos.T]
            out.append(np.r_[u,TEXT[COMMANDS.index(cmd)],y])
    print(name,len(out),flush=True)
    return np.array(out,dtype='f')
sets=[dataset(k) for k in runs]
tr,va,te=[t.tensor(x,device=dev) for x in [np.vstack(sets[:-2]),sets[-2],sets[-1]]]
mu=tr[:,:-3].mean(0)
sd=tr[:,:-3].std(0).clamp_min(.08)
def xy(a):return ((a[:,:-3]-mu)/sd).clamp(-5,5),a[:,-3:]
x,y=xy(tr);vx,vy=xy(va);tx,ty=xy(te)
net=nn.Sequential(nn.Linear(x.shape[1],96),nn.ReLU(),nn.Dropout(.10),nn.Linear(96,48),nn.ReLU(),nn.Linear(48,3)).to(dev)
opt=t.optim.AdamW(net.parameters(),lr=.002)
best=1e6
for epoch in range(100):
    net.train()
    for ids in t.randperm(len(x),device=dev).split(128):
        loss=nn.functional.smooth_l1_loss(net(x[ids]),y[ids],beta=.15)
        opt.zero_grad();loss.backward();opt.step()
    net.eval()
    with t.no_grad():
        err=(net(vx)-vy).norm(dim=1).mean().item()
        if err<best:
            best,weights,chosen=err,copy.deepcopy(net.state_dict()),epoch+1
net.load_state_dict(weights)
def arr(a):return a.detach().cpu().numpy()
def metric(a):return round(float((a-ty).norm(dim=1).mean()),5)
with t.no_grad():
    pred=net(tx)
    noimg=tx.clone();noimg[:,:240]=0
    notext=tx.clone();notext[:,245:]=0
    results=dict(device=dev,frames=dict(zip(runs,map(len,sets))),train=len(tr),validation=len(va),test=len(te),epochs=100,selected=chosen,val_m=best,
                 mean_error_m=metric(pred),zero_m=metric(t.zeros_like(ty)),velocity_m=metric(te[:,240:243]),mask_image_m=metric(net(noimg)),mask_command_m=metric(net(notext)),
                 p90_m=float((pred-ty).norm(dim=1).quantile(.9)),per_axis_mae_m=arr((pred-ty).abs().mean(0)).tolist())
params=dict(mu=arr(mu),sd=arr(sd),tasks=COMMANDS)
for i,l in enumerate([net[0],net[3],net[5]]):
    params['w'+str(i)]=arr(l.weight);params['b'+str(i)]=arr(l.bias)
np.savez_compressed(ROOT/'vla_weights.npz',**params)
load.cache_clear()
check=np.array([predict(a[:245])[np.argmin(((TEXT-a[245:-3])**2).sum(1))] for a in sets[-1]])
results['max_export_diff']=float(abs(check-arr(pred)).max())
assert results['max_export_diff']<.0001
print(results)
(ROOT/'vla_metrics.json').write_text(json.dumps(results,indent=2))

