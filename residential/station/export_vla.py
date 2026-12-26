from pathlib import Path
import csv,json,numpy as np
from vla_policy import TASKS,COMMANDS

def reference(folder,history):
    """Offline evaluation only. Never pass future values to the model."""
    rows=list(csv.DictReader((folder/'flight.csv').open()))
    ts=np.array([float(r['t']) for r in rows])
    pos=np.array([[float(r[k]) for k in 'xyz'] for r in rows])
    samples={}
    for k,f in enumerate(history):
        a=f['t']
        i=ts.searchsorted(a,side='right')-1
        j=ts.searchsorted(a+1)
        if 'vla' not in f or i<0 or j>=len(ts) or max(np.diff(ts[i:j+1]))>.35:continue
        cmd=TASKS.get(rows[i]['label'])
        if not cmd:continue
        y=[np.interp(a+1,ts,c)-np.interp(a,ts,c) for c in pos.T]
        samples[k]=dict(cmd=cmd,y=y)
    return samples

if __name__=='__main__':
    from server import Feed
    root=Path(__file__).resolve().parent
    run=root/'results/fleet-k6lOa7AI'
    feed=Feed(run)
    feed.update()
    hist=feed.mapping.history
    refs=reference(run,hist)
    metrics=json.loads((root/'vla_metrics.json').read_text())
    errors=[np.linalg.norm(np.array(hist[i]['vla'][v['cmd']])-v['y']) for i,v in refs.items()]
    print('frames',len(hist),'samples',len(refs),'error',np.mean(errors),flush=True)
    assert len(refs)==metrics['test'] and abs(np.mean(errors)-metrics['mean_error_m'])<.0001
    xyz=np.array([f['p'] for f in hist])
    mid=(xyz.min(0)+xyz.max(0))/2
    feed.details.update(vlaRef=refs,vlaScore=metrics,side='blind',bounds=[*mid[:2],max(np.ptp(xyz,axis=0))+4])
    feed.write_output(root/'VLA')
