import os
os.environ['OPENBLAS_NUM_THREADS']='1'
from build_data import *
from policy13 import *
from policy12 import forecast
from verify import forward
def display(c):
    return {'靠近管道':'返航末段下降','进入转角':'转向后进新墙面','驶出转角':'转向前离开墙面'}.get(c,c)
def writecsv(name,rs):
    with (DIR/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rs[0]);w.writeheader();w.writerows(rs)
def main():
    cfg=json.loads((DIR/'freeze13.json').read_text())
    provenance=json.loads((DIR/'source.json').read_text())
    assert cfg['train']==RUNS[:8] and all(r['shared']==0 for r in provenance)
    for f,v in cfg['source'].items():assert sha(DIR/f)==v
    models={}
    for key,v in cfg['files'].items():
        file=DIR/(key+'.npz')
        assert sha(file)==v
        with np.load(file) as z:models[key]=dict(z)
    stats=[];samples=[];timeline=[]
    for r in provenance:
        if r['split']=='train':continue
        rid=r['run'];assert sha(FEATURES/(rid+'.npz'))==r['sha']
        x,h,y,t,c=dataset([rid])
        preds={'original':forward(x),'v12':forecast(x),'velocity':x[:,240:243]}
        for m,w in models.items():
            parts=components(x,h,w,m)
            preds[m]=adjust(x,blend(*parts,*w['mix']))
            if m!='full':preds[m+'_matched']=adjust(x,blend(*parts,*models['full']['mix']))
        err={k:np.linalg.norm(y-p,axis=1)*100 for k,p in preds.items()}
        stats.append(dict(run=rid,split=r['split'],n=len(t),**{k:v.mean() for k,v in err.items()},p90=np.percentile(err['full'],90),p90_v12=np.percentile(err['v12'],90)))
        for i,a in enumerate(t):
            row=dict(run=rid,split=r['split'],t=a,cmd=display(commands[c[i]]),phase_age=h[i,0],**{k:v[i] for k,v in err.items()})
            samples.append(row)
            if r['split']=='test':
                timeline.append(dict(**row,target=y[i].tolist(),pred=preds['full'][i].tolist(),p12=preds['v12'][i].tolist(),p0=preds['original'][i].tolist()))
    writecsv('flights13.csv',stats);writecsv('timeline13.csv',timeline)
    writecsv('errors13.csv',samples)
    summary={};stages=[]
    for split in ['extra','early','validation','test']:
        group=[a for a in stats if a['split']==split]
        macro={k:np.mean([a[k] for a in group]) for k in list(err)+['p90','p90_v12']}
        compare={}
        for k in err:
            if k=='full':continue
            d=np.array([r['full']-r[k] for r in group])
            compare[k]=dict(wins=int((d<0).sum()),delta=d.mean(),ci=np.percentile(np.random.default_rng(142).choice(d,(10000,len(d))).mean(1),[2.5,97.5]).tolist() if len(d)>1 else None)
        summary[split]=dict(runs=len(group),n=sum(r['n'] for r in group),macro=macro,compare=compare)
        print(split,len(group),summary[split]['n'],{k:round(float(v),3) for k,v in macro.items()},compare['v12']['wins'])
        for cmd in commands:
            sub=[a for a in samples if a['split']==split and a['cmd']==display(cmd)]
            if sub:stages.append(dict(split=split,cmd=display(cmd),n=len(sub),**{k:np.mean([r[k] for r in sub]) for k in err}))
    writecsv('stages13.csv',stages)
    (DIR/'summary13.json').write_text(json.dumps(summary,indent=2),'utf8')
if __name__=='__main__':main()

