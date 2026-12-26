"""Fixed trajectory sensitivity study. No new flights and no controller feedback."""
from volume_flow import fixture,sample,Path,np,json
from volume_review import candidate,profile,Rotation
from blind_policy import world,evidence
from pipe_route import read
import csv,sys

def sweep(d,target,extra=False):
    events=json.loads((d/'events.json').read_text())
    def stamp(k,label):return next(t for t,key,v,_ in events if key==k and v==label)
    trigger=next(e[0] for e in events if e[1]=='anomaly')
    h=next(e[2] for e in reversed(events) if e[1]=='sense' and e[0]<=trigger)
    sign=next(e[2]['sign'] for e in events if e[1]=='found')
    yaw=h['yaw']
    start=stamp('plan','free_tracer_up');turn=stamp('plan','free_tracer_down')
    stop=stamp('plan','free_tracer_back')
    data=np.loadtxt(d/'instrument.csv',skiprows=1,delimiter=',')
    data=data[data[:,0]<stop];t=data[:,0]
    ref=np.loadtxt(d/'reference.csv',skiprows=1,delimiter=',')
    path=np.array([np.interp(t,ref[:,0],v) for v in ref[:,1:4].T]).T
    q=[]
    for f in sorted(d.glob('frame_*.npz')):
        if not trigger-15<int(f.stem[6:])/1000<trigger:continue
        ts,v=read(f)
        if len(v):q.append(np.c_[Rotation.from_euler('z',-yaw).apply(v),np.full(len(v),ts)])
    q=np.vstack(q)
    # Use the position and visible header at the decision, not the previous scan stop.
    here=next(e[3] for e in events if e[1]=='anomaly')
    h=evidence(q[q[:,3]>=trigger-4.2],here,yaw,sign)
    if not h:raise ValueError('missing header at decision time')
    def hit(y,extended=True):
        data[:,4]=y
        return candidate(data[(t<trigger)&(t>trigger-18)],q,h,yaw,sign,extended)
    observed=hit(data[:,4].copy())
    original=next(e[2] for e in events if e[1]=='anomaly')
    if not observed or abs(observed['u']-original['u'])>.1:
        raise ValueError('recorded trigger could not be reproduced')
    rows=[];rng=np.random.default_rng(441)
    if extra:
        rng=np.random.default_rng(1974)
    for dx in ((-.35,-.1,.1,.35) if extra else (-.2,0.,.2)):
        for ratio in ((.14,.35,.55,.76,.93) if extra else (.22,.44,.66,.84)):
            g=fixture(d,ratio=ratio,wind=(dx,1.),h=.375 if extra else .45)
            y=sample(g,path)
            noise=rng.normal(0,.001,len(y))
            false_alarm=hit(np.maximum(0,noise)) is not None
            for i,dt in enumerate(np.diff(t),1):
                y[i]=y[i-1]+(-np.expm1(-dt/.42))*(y[i]-y[i-1])
            baseline=hit(np.maximum(0,y+noise),False)
            info=hit(np.maximum(0,y+noise))
            window=data[(t<trigger)&(t>trigger-18)]
            v=window[:,4]
            pos=sign*Rotation.from_euler('z',-yaw).apply(window[:,1:4])[:,1]
            peak=np.average(pos,weights=np.maximum(v-.65*v.max(),0)) if v.max()>0 else np.nan
            err=None
            if info and abs(info['u']-next(e[2]['u'] for e in events if e[1]=='anomaly'))<.3:
                up=profile(data[(t>=start)&(t<turn)])
                down=profile(data[t>=turn])
                if up is not None and down is not None and abs(up-down)<.75 and h['z']<=(up+down)/2<=info['top']:
                    p=world(yaw,sign,h['x'],info['u'],(up+down)/2)
                    err=float(np.linalg.norm(p-g['source']))
            rows.append(dict(wind_x=dx,wind_y=1.,source_z=round(g['source'][2],3),base_trigger=int(baseline is not None),triggered=int(info is not None),
                peak_signal=round(v.max(),5),peak_to_branch_m=round(abs(peak-original['u']),3),
                error_m=round(err,4) if err is not None else '',within_50cm=int(err is not None and err<.5),
                control_alarm=int(false_alarm),balance=g['mass_error']))
    with (target/('holdout.csv' if extra else 'sensitivity.csv')).open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader();writer.writerows(rows)
    return rows

if __name__=='__main__':
    for extra in (False,True):sweep(*map(Path,sys.argv[1:3]),extra=extra)
