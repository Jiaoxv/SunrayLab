"""Use history from flight.csv, never infer past from target-filtered frame lists."""
from pathlib import Path
import sys,os,csv,json,hashlib,bisect
import numpy as np
DIR=Path(__file__).resolve().parent
PREV=DIR.parent/'vla_v1_2'
sys.path.insert(0,str(PREV))
from prepare import manifest,EXTRA,ST,CACHE,BASE,RUNS,commands
from vla_policy import TASKS,TEXT
from verify import data,sha
FEATURES=DIR/'features'
def context(t,ts,poses,labels):
    j=bisect.bisect_right(ts,t)-1
    if j<0 or t-ts[j]>.35:raise ValueError('missing or stale state')
    start=bisect.bisect_left(ts,ts[j]-4,0,j+1)
    times=np.asarray(ts[start:j+1]);p=np.asarray(poses[start:j+1])
    gaps=np.where(np.diff(times)>.35)[0]
    if len(gaps):
        cut=gaps[-1]+1;times=times[cut:];p=p[cut:];start+=cut
    assert times[-1]<=t
    k=j
    while k>start and labels[k-1]==labels[j]:k-=1
    vals=[min(t-ts[k],4.),t-ts[j]]
    for s in (.24,.56,1.0):
        if times[-1]-times[0]<s-.00001:
            vals.extend([0.,0.,0.,0.])
        else:
            earlier=np.array([np.interp(times[-1]-s,times,col) for col in p.T])
            vals.extend([*((p[-1]-earlier)/s),1.])
    return np.asarray(vals,'f')
def rows():
    with (BASE/'inventory.csv').open(encoding='utf-8-sig') as f:
        early=[dict(r,split='early') for r in csv.DictReader(f) if r['split']=='unverified_scene' and r['exit']=='0']
    return manifest()+early
def extract(r):
    name=r['run'];folder=(ST/'results' if r['source']=='local' else EXTRA)/('fleet-'+name)
    with (folder/'flight.csv').open() as f:rec=list(csv.DictReader(f))
    ts=np.array([float(a['t']) for a in rec])
    pos=np.array([[float(a[k]) for k in 'xyz'] for a in rec])
    labels=[a['label'] for a in rec]
    assert np.isfinite(pos).all() and np.all(np.diff(ts)>=0)
    fp=np.column_stack([ts-ts[0],pos]).astype('<f8').round(5)
    assert hashlib.sha256(fp.tobytes()).hexdigest()==r['trajectory']
    if r['split']=='early':
        x,y,info=data(folder)
        good=[i for i,a in enumerate(info) if -.12<=a['depth_offset_s']<=0 and a['command_age_s']<=.35]
        if not good:return dict(run=name,split='early',n=0)
        t=np.array([info[i]['t'] for i in good])
        cmd=np.array([commands.index(info[i]['cmd']) for i in good])
        x=x[good];y=y[good]
        assert set(labels)&set(TASKS)<={'home','approach'}
    else:
        with np.load(CACHE/(name+'.npz')) as z:x,y,t,cmd=z['x'],z['y'],z['ts'],z['cmd']
    hist=np.stack([context(a,ts,pos,labels) for a in t])
    assert all(TASKS[labels[bisect.bisect_right(ts,a)-1]]==commands[c] for a,c in zip(t,cmd))
    assert np.array_equal(x[:,245:],TEXT[cmd])
    assert np.isfinite(hist).all()
    path=FEATURES/(name+'.npz')
    np.savez_compressed(path,x=x,h=hist,y=y,t=t,c=cmd)
    return dict(run=name,split=r['split'],n=len(x),sha=sha(path))
def dataset(ids):
    chunks=[]
    for rid in ids:
        with np.load(FEATURES/(rid+'.npz')) as z:chunks.append(tuple(z[k] for k in ('x','h','y','t','c')))
    return tuple(np.concatenate(a) for a in zip(*chunks))
if __name__=='__main__':
    from concurrent.futures import ProcessPoolExecutor
    FEATURES.mkdir(exist_ok=True)
    runs=rows();assert len(set(r['trajectory'] for r in runs))==len(runs)
    with ProcessPoolExecutor(5) as pool:result=list(pool.map(extract,runs))
    known=set()
    for r in result:
        if not r['n']:continue
        x,h,*_=dataset([r['run']])
        fingerprints={hashlib.sha256(v.tobytes()).hexdigest() for v in x}
        r['shared']=len(known&fingerprints);known.update(fingerprints)
        print(r['split'],r['run'],r['n'],r['shared'])
    (DIR/'source.json').write_text(json.dumps(result,indent=2),'utf8')

