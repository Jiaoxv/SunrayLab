"""Extract only known splits. Extra archives are for post-freeze comparisons."""
from pathlib import Path
import sys,os,csv,hashlib
import numpy as np
HERE=Path(__file__).resolve().parent
BASE=HERE.parent/'vla_v1_1'
sys.path.insert(0,str(BASE))
from verify import RUNS,ST,data,commands
EXTRA=Path(os.environ.get('VLA_EXTRA',r'C:\Users\111\Doubao\chats\2026-12-22\new-chat-1'))/'Sunray-Next/residential/station/results'
CACHE=HERE/'cache'
def manifest():
    with (BASE/'inventory.csv').open(encoding='utf-8-sig') as f:
        return [r for r in csv.DictReader(f) if r['split'] in ('train','validation','test') or r['split']=='extra' and r['exit']=='0']
def extract(r):
    name=r['run'];d=(ST/'results' if r['source']=='local' else EXTRA)/('fleet-'+name)
    with (d/'flight.csv').open() as f:tr=np.array([[float(row[c]) for c in 'txyz'] for row in csv.DictReader(f)],dtype='<f8')
    tr[:,0]-=tr[0,0]
    assert hashlib.sha256(tr.round(5).tobytes()).hexdigest()==r['trajectory']
    x,y,info=data(d)
    assert len(x)==int(r['samples'])
    keep=[i for i,a in enumerate(info) if -.12<=a['depth_offset_s']<=0 and a['command_age_s']<=.35]
    t=np.array([info[i]['t'] for i in keep])
    labels=np.array([commands.index(info[i]['cmd']) for i in keep])
    np.savez_compressed(CACHE/(name+'.npz'),x=x[keep],y=y[keep],ts=t,cmd=labels)
    return name,len(keep)
if __name__=='__main__':
    from concurrent.futures import ProcessPoolExecutor
    CACHE.mkdir(exist_ok=True)
    with ProcessPoolExecutor(5) as pool:
        for row in pool.map(extract,manifest()):print(*row,flush=True)

