from prepare import *
from policy12 import *
from verify import forward
import json
def save_table(name,rows):
    with (HERE/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
def main():
    cfg=json.loads((HERE/'freeze.json').read_text())
    assert cfg['train']==RUNS[:8]
    models={}
    for mode,digest in cfg['sha256'].items():
        f=HERE/('candidate.npz' if mode=='full' else mode+'.npz')
        assert hashlib.sha256(f.read_bytes()).hexdigest()==digest
        with np.load(f) as z:models[mode]=dict(z)
    records=[];timeline=[];samples=[]
    for r in manifest():
        if r['split']=='train':continue
        with np.load(CACHE/(r['run']+'.npz')) as z:x,y,t,cmd=z['x'],z['y'],z['ts'],z['cmd']
        assert np.array_equal(x[:,245:],models['full']['text'][cmd])
        preds=dict(original=forward(x),velocity=x[:,240:243],candidate=forecast(x))
        for m,w in models.items():
            if m=='full':continue
            ds=[apply(x,{k:w[k][i] for k in ('w0','w1','w2','b0','b1','b2')},m) for i in range(len(cfg['seeds']))]
            preds[m+'_same_scale']=adjust(x,np.mean(ds,axis=0)*cfg['chosen']['full'])
            preds[m]=adjust(x,np.mean(ds,axis=0)*cfg['chosen'][m])
        errors={k:np.linalg.norm(y-p,axis=1)*100 for k,p in preds.items()}
        records.append(dict(run=r['run'],split=r['split'],n=len(x),**{k:float(a.mean()) for k,a in errors.items()},p90=float(np.percentile(errors['candidate'],90)),original_p90=float(np.percentile(errors['original'],90))))
        if r['split']=='extra':
            for j,c in enumerate(cmd):
                samples.append(dict(run=r['run'],cmd=commands[c],t=t[j],**{k:a[j] for k,a in errors.items()}))
        if r['split']=='test':
            for j,c in enumerate(cmd):
                timeline.append(dict(t=t[j],cmd=commands[c],target=y[j].tolist(),pred=preds['candidate'][j].tolist(),**{k:a[j] for k,a in errors.items()}))
    save_table('flights.csv',records);save_table('timeline.csv',timeline)
    external=[r for r in records if r['split']=='extra']
    assert len(external)==36 and len(timeline)==328
    macro={k:np.mean([a[k] for a in external]) for k in errors}
    pairs={}
    for k in ['original','velocity','motion','no_image','no_command','no_command_same_scale','no_image_same_scale']:
        diff=np.array([a['candidate']-a[k] for a in external])
        pairs[k]=dict(delta=float(diff.mean()),wins=int((diff<0).sum()),interval=np.percentile(np.random.default_rng(142).choice(diff,(10000,len(diff))).mean(1),[2.5,97.5]).tolist())
    stages=[]
    for c in commands:
        group=[a for a in samples if a['cmd']==c]
        if group:stages.append(dict(cmd=c,n=len(group),**{k:np.mean([a[k] for a in group]) for k in errors}))
    save_table('stages.csv',stages)
    summary=dict(n=len(samples),macro=macro,paired=pairs,validation=records[0],test=records[1])
    (HERE/'summary.json').write_text(json.dumps(summary,indent=2),'utf8')
    print(summary)
if __name__=='__main__':main()

