"""Independent feature, forward and embedded archive audit. No training imports."""
import csv, json, hashlib, gzip, base64, struct, sys, os
from pathlib import Path
import numpy as np
OUT=Path(__file__).resolve().parent
ST=OUT.parents[1]/'residential/station'
sys.path.insert(0,str(ST))
from vla_policy import TASKS
RUNS='mNguoCnr rKA92NU6 GjLpEYoQ o5xc7mYf IUsmoiPG Atzm29Bz jqgDoyFG awyIHwD0 XpbUiJ4H k6lOa7AI'.split()
MODEL=ST/'vla_weights.npz'
with np.load(MODEL) as z: W=dict(z)
commands=list(W['tasks'])
vocab=sorted(set(''.join(commands)))
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def save(name,obj):
    (OUT/name).write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False),'utf8')
def table(name,rows):
    with (OUT/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
def features(f,cmd):
    rgb,d=f['rgb'],f['depth']
    if rgb.shape!=(120,160,3) or d.shape!=(120,160):return
    mask=(d>.25)&(d<9)
    if mask.sum()<100:return
    blocks=np.concatenate([rgb.astype('f')/255,np.where(mask,d/9,0)[...,None],mask[...,None]],axis=2)
    a=blocks.reshape(6,20,8,20,5).mean(axis=(1,3))
    x,y,z,w=f['rotation']
    v=np.r_[a.ravel(),f['velocity'],2*(w*z+x*y),1-2*(y*y+z*z),[int(c in cmd) for c in vocab]].astype('f')
    if np.isfinite(v).all():return v
def forward(x,mask=None):
    a=np.clip((x-W['mu'])/W['sd'],-5,5)
    if mask is not None:a[:,mask]=0
    for i in range(3):
        a=a@W[f'w{i}'].T+W[f'b{i}']
        if i<2:a=a.clip(min=0)
    return a
def data(folder):
    with (folder/'flight.csv').open() as file:rows=list(csv.DictReader(file))
    ts=np.array([float(r['t']) for r in rows])
    xyz=np.array([[float(r[c]) for c in 'xyz'] for r in rows])
    assert np.all(np.diff(ts)>=0)
    xs=[];ys=[];info=[]
    for k,p in enumerate(sorted(folder.glob('frame_*.npz'))):
        with np.load(p) as f:
            t=float(f['t']); i=np.searchsorted(ts,t,'right')-1
            if i<0 or (cmd:=TASKS.get(rows[i]['label'])) is None:continue
            j=np.searchsorted(ts,t+1)
            if j>=len(ts) or np.diff(ts[i:j+1]).max()>.35:continue
            if not {'rgb','depth','velocity','rotation','td'}<=set(f.files):continue
            v=features(f,cmd)
            if v is None:continue
            assert ts[i]<=t
            y=[np.diff(np.interp([t,t+1],ts,c))[0] for c in xyz.T]
            info.append(dict(frame=k,t=t,cmd=cmd,command_age_s=t-ts[i],depth_offset_s=float(f['td'])-t))
            xs.append(v);ys.append(y)
    return np.asarray(xs,'f'),np.asarray(ys),info
def archive():
    s=(ST/'VLA/Station.html').read_text('utf8')
    raw=gzip.decompress(base64.b64decode(s.split('window.archive="',1)[1].split('"',1)[0]))
    meta=json.JSONDecoder().raw_decode(s.split(';window.meta=',1)[1])[0]
    h=[];idx=0
    while idx<len(raw):
        size,n=struct.unpack_from('<II',raw,idx)
        frame=json.loads(raw[idx+8:idx+8+n]); assert frame['i']==len(h)
        h.append(frame);idx+=4+size
    assert idx==len(raw)
    return h,meta['vlaRef']
def main():
    d=ST/'results'/('fleet-'+RUNS[-1])
    x,y,info=data(d); pred=forward(x)
    h,refs=archive()
    assert len(h)==567 and len(info)==361 and set(map(int,refs))=={r['frame'] for r in info}
    dif=[];err=[]
    for r,v,a in zip(info,pred,y):
        k=r['frame'];ref=refs[str(k)];cmd=r['cmd']
        assert ref['cmd']==cmd and abs(h[k]['t']-r['t'])<1e-7 and np.allclose(ref['y'],a,rtol=0,atol=1e-8)
        w=np.array(h[k]['vla'][cmd]);dif.append(abs(v-w).max());err.append(np.linalg.norm(w-a))
        r.update(pred=v.tolist(),target=a.tolist(),error_cm=np.linalg.norm(v-a)*100,web_error_cm=err[-1]*100)
    norm=lambda p:np.linalg.norm(p-y,axis=1)*100
    result=dict(weights_sha256=sha(MODEL),web_sha256=sha(ST/'VLA/Station.html'),flight_sha256=sha(d/'flight.csv'),
        frames=len(h),samples=len(x),mean_cm=norm(pred).mean(),p90_cm=np.percentile(norm(pred),90),
        velocity_cm=norm(x[:,240:243]).mean(),zero_cm=norm(0).mean(),web_cm=np.mean(err)*100,max_component_diff_m=float(max(dif)),
        depth_after_t=sum(r['depth_offset_s']>0 for r in info),max_depth_offset_s=max(r['depth_offset_s'] for r in info))
    print(result)
    assert max(dif)<.00001 and np.allclose([result[k] for k in ['mean_cm','p90_cm','velocity_cm']],[3.441,6.322,7.145],rtol=0,atol=.001)
    save('verified.json',result);table('test_frames.csv',info)
if __name__=='__main__':main()

