"""Post-flight checks. The only consumer of simulator reference logs."""
import sys,csv,json
from pathlib import Path
import numpy as np
from features import features,gas_experiment,header

def assess(folder,regression=False):
    if not (folder/'exit.txt').is_file():raise RuntimeError('flight in progress')
    # Only a translation to the launch origin. No best-fit rotation or scale.
    r=np.loadtxt(folder/'reference.csv',delimiter=',',skiprows=1)
    f=np.loadtxt(folder/'fusion.csv',delimiter=',',skiprows=1)
    ok=(f[:,0]>=r[0,0])&(f[:,0]<=r[-1,0])
    f=f[ok];t=f[:,0]
    actual=np.stack([np.interp(t,r[:,0],x) for x in r[:,1:4].T],1)
    err=(f[:,1:4]-f[0,1:4])-(actual-actual[0])
    magnitude=np.linalg.norm(err,axis=1)
    pad=json.loads((folder/'pad.json').read_text())
    lines=features(folder/'tracks.csv')
    main=header(lines)
    height=[round(g['b'][2]-g['a'][2],2) for g in lines if g['axis']=='z']
    events=json.loads((folder/'events.json').read_text())
    reviews=[e for e in events if e[1]=='arrive' and e[2].startswith('revisit_')]
    gas=json.loads((folder/'gas.json').read_text()) if (folder/'gas.json').is_file() else {}
    rows=list(csv.DictReader((folder/'flight.csv').open()))
    rep=dict(run=folder.name,side=pad['side'],passed=(folder/'exit.txt').read_text().strip()=='0' and
        'DISARMED' in (folder/'task.log').read_text() and any(e[1]=='complete' for e in events),
        keyframes=len(list(folder.glob('frame_*.npz'))),duration_s=round(t[-1]-t[0],3),
        rmse_m=float(np.sqrt(np.mean(magnitude**2))),p95_m=float(np.percentile(magnitude,95)),
        peak_m=float(magnitude.max()),axis_rmse_m=np.sqrt(np.mean(err**2,axis=0)).tolist(),
        max_height_m=float(actual[:,2].max()),home_xy_m=float(np.linalg.norm(actual[-1,:2]-actual[0,:2])),
        last_height_m=float(actual[-1,2]),max_pose_gap_s=float(np.max(np.diff(t))),
        min_forward_m=min(float(k['forward']) for k in rows if float(k['z'])>1),
        final_y_span_m=float(np.ptp(actual[:,1])),ego_blended_samples=max(int(k['used']) for k in rows),
        upright_extents_m=height,header_m=main['b'][1]-main['a'][1] if main else None,
        synthetic_error_m=gas.get('errors'),reviewed=len(reviews))
    if regression and main:
        series=[[float(row[k]) for k in 'txyz'] for row in rows if row['label']=='survey_low']
        experiments=[]
        for seed in (100,200,300):
            for clean in (True,False):
                report=gas_experiment(lines,series,folder,clean=clean,seed=seed,save=False)
                if not report:continue
                experiments.append(dict(seed=seed,clean=clean,predictions=len(report['points']),errors_m=report['errors']))
        rep['regression']=experiments
    np.savetxt(folder/'error.csv',np.c_[t,err,magnitude],delimiter=',',header='t,ex,ey,ez,norm')
    (folder/'score.json').write_text(json.dumps(rep,indent=2))
    return rep
if __name__=='__main__':
    for d in sys.argv[1:]:print(json.dumps(assess(Path(d),True)))
