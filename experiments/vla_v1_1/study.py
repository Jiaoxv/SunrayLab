"""Fixed protocol. Every fitted model sees only the original development flights."""
from verify import *
from collections import defaultdict
import torch as t, copy
from torch import nn
t.set_num_threads(3)
EXT=Path(os.getenv('VLA_EXTRA',r'C:\Users\111\Doubao\chats\2026-12-22\new-chat-1'))
def trajectory(d):
    with (d/'flight.csv').open() as file: rows=list(csv.DictReader(file))
    a=np.array([[float(r[k]) for k in 'txyz'] for r in rows],dtype='<f8')
    if a.size:a[:,0]-=a[0,0]
    return hashlib.sha256(a.round(5).tobytes()).hexdigest(),len(rows)
def collect():
    paths={};records=[];datafiles={};seen={};seen_ids=set();features_seen={}
    for p in sorted((EXT/'validation').rglob('*.path')):
        run=Path(p.read_text().strip()).name
        if run.startswith('fleet-'):paths[run]=p.parent.name+'/'+p.stem
    main=ST/'results'
    src=[main/('fleet-'+i) for i in RUNS]
    src+=sorted(p.parent for p in main.glob('fleet-*/flight.csv') if p.parent not in src)
    src+=sorted(p.parent for p in (EXT/'Sunray-Next/residential/station/results').glob('fleet-*/flight.csv'))
    for d in src:
        rid=d.name[6:];fp,n=trajectory(d)
        fx=d/'fixture.json'; f=json.loads(fx.read_text()) if fx.exists() else {}
        row=dict(run=rid,source='local' if d.parent==main else 'extra',case=paths.get(d.name,''),building=f.get('asset','unknown'),seed=f.get('seed',''),rows=n,trajectory=fp,exit=(d/'exit.txt').read_text().strip() if (d/'exit.txt').exists() else '?',split='extra',samples=0,shared_inputs=0,depth_after=0)
        records.append(row)
        if fp in seen:
            row['split']='duplicate:'+seen[fp];continue
        assert rid not in seen_ids
        seen_ids.add(rid);seen[fp]=rid
        if rid in RUNS:row['split']='train' if rid in RUNS[:8] else 'validation' if rid==RUNS[8] else 'test'
        if not fx.exists():
            row['split']='unverified_scene';continue
        x,y,info=data(d)
        row['samples']=len(x);row['depth_after']=sum(a['depth_offset_s']>0 for a in info)
        if not len(x):row['split']='no_samples';continue
        keys={hashlib.sha256(v.tobytes()).digest() for v in x}
        row['shared_inputs']=sum(k in features_seen for k in keys)
        features_seen.update(dict.fromkeys(keys,rid))
        datafiles[rid]=(row,x,y,np.array([r['cmd'] for r in info]))
        print(row['split'],rid,len(x),flush=True)
    table('inventory.csv',records)
    return datafiles
def fit(x,y,v,u,keep):
    t.manual_seed(142)
    mat=t.tensor(x);mu=mat.mean(0);sd=mat.std(0).clamp_min(.08)
    def encode(a):
        z=((t.tensor(a)-mu)/sd).clamp(-5,5)
        z[:,~keep]=0
        return z
    a,b,c,d=encode(x),t.tensor(y,dtype=t.float32),encode(v),t.tensor(u,dtype=t.float32)
    net=nn.Sequential(nn.Linear(a.size(1),96),nn.ReLU(),nn.Dropout(.1),nn.Linear(96,48),nn.ReLU(),nn.Linear(48,3))
    opt=t.optim.AdamW(net.parameters(),lr=.002)
    best=np.inf
    for epoch in range(100):
        net.train()
        for ids in t.randperm(len(a)).split(128):
            loss=nn.functional.smooth_l1_loss(net(a[ids]),b[ids],beta=.15)
            opt.zero_grad();loss.backward();opt.step()
        net.eval()
        with t.no_grad():
            e=(net(c)-d).norm(dim=1).mean().item()
            if e<best:best,state,chosen=e,copy.deepcopy(net.state_dict()),epoch+1
    net.load_state_dict(state)
    return lambda z:net(encode(z)).detach().numpy(),chosen
def study():
    sets=collect()
    def join(ids):return tuple(np.vstack([sets[i][j] for i in ids]) for j in [1,2])
    x,y=join(RUNS[:8]);v,u=join([RUNS[8]])
    assert [len(x),len(v),len(sets[RUNS[9]][1])]==[2474,315,361]
    delta=max(abs(x.astype(float).mean(0)-W['mu']).max(),abs(x.astype(float).std(0,ddof=1).clip(.08)-W['sd']).max())
    assert delta<1e-5
    idx=np.arange(x.shape[1])
    masks=dict(full=idx>=0,motion=(idx>=240)&(idx<245),no_image=idx>=240,no_command=idx<245)
    models={k:fit(x,y,v,u,m) for k,m in masks.items()}
    rows=[];stages=[];folds=[]
    def report(rid,m,xx,yy,cmd):
        base={k:m[k] for k in ['run','building','seed','split','exit','case']}
        pred=dict(frozen=forward(xx),velocity=xx[:,240:243],zero=np.zeros_like(yy),mask_image=forward(xx,slice(0,240)),mask_command=forward(xx,slice(245,None)))
        pred.update({'fit_'+k:f(xx) for k,(f,_) in models.items()})
        errors={k:100*np.linalg.norm(p-yy,axis=1) for k,p in pred.items()}
        def score(ix):return dict(n=int(ix.sum()),**{k:float(e[ix].mean()) for k,e in errors.items()},p90=float(np.percentile(errors['frozen'][ix],90)))
        rows.append(dict(**base,**score(np.ones(len(xx),bool))))
        for label in np.unique(cmd):stages.append(dict(**base,command=label,**score(cmd==label)))
    for rid,(m,xx,yy,cmd) in sets.items():
        if m['split'] in ['test','extra']:report(rid,m,xx,yy,cmd)
    table('flights_cm.csv',rows);table('stages_cm.csv',stages)
    # Within the original eight training flights only. Fixed last non-held run for validation.
    for house in sorted({sets[i][0]['building'] for i in RUNS[:8]}):
        keep=[i for i in RUNS[:8] if sets[i][0]['building']!=house]
        held=[i for i in RUNS[:8] if i not in keep]
        train=join(keep[:-1]);val=join(keep[-1:]);xx,yy=join(held)
        fold=dict(held_building=house,train=keep[:-1],validation=keep[-1],held_runs=held,n=len(xx))
        for k,mask in masks.items():
            model,ep=fit(*train,*val,mask)
            fold[k]=float(np.linalg.norm(model(xx)-yy,axis=1).mean()*100);fold[k+'_epoch']=ep
        fold.update(velocity=float(np.linalg.norm(xx[:,240:243]-yy,axis=1).mean()*100),zero=float(np.linalg.norm(yy,axis=1).mean()*100))
        folds.append(fold);print(fold)
    table('building_folds_cm.csv',folds)
    complete=[r for r in rows if r['split']=='extra' and r['exit']=='0']
    assert complete
    groups={}
    for key in ['frozen','velocity','zero','mask_image','mask_command','fit_full','fit_motion','fit_no_image','fit_no_command']:
        groups[key]=float(np.mean([r[key] for r in complete]))
    save('study.json',dict(normalization_max_delta=delta,epochs={k:e for k,(_,e) in models.items()},seed=142,torch=t.__version__,complete_extra=len(complete),samples=sum(r['n'] for r in complete),macro_cm=groups,better_than_velocity=sum(r['frozen']<r['velocity'] for r in complete)))
if __name__=='__main__':study()

