"""Postflight only. Independent scoring and offline 3D instrument viewer."""
from pathlib import Path
import numpy as np
import json,sys,shutil
from blind_policy import world
from blind_audit import evaluate
from blind_report import report

def export(d,target):
    for name in ['volume.npz','instrument.csv','instrument.log']:
        shutil.copyfile(d/name,target/name)
    run=json.loads((target/'check.json').read_text())
    events=json.loads((d/'events.json').read_text())
    rows=np.loadtxt(d/'instrument.csv',delimiter=',',skiprows=1)
    with np.load(d/'volume.npz') as raw:g=dict(raw)
    source=g['source']
    alerts=[e for e in events if e[1]=='anomaly']
    fixes=[e for e in events if e[1]=='localized']
    arrivals=[e for e in events if e[1]=='arrive' and e[2].startswith('free_tracer_')]
    peak=None;point=None;start=None;end=None
    if alerts:
        start=alerts[0][0]
        h=next(e[2] for e in reversed(events) if e[0]<=start and e[1]=='sense')
        sign=next(e[2]['sign'] for e in events if e[1]=='found')
        peak=world(h['yaw'],sign,h['x'],alerts[0][2]['peak'],h['z'])
    if fixes:
        end=fixes[0][0]
        point=np.array(fixes[0][2]['point'])
    error=lambda x:float(np.linalg.norm(source-x)) if x is not None else None
    valid=bool(len(alerts)==len(fixes)==1 and start<end and
        [e[2][12:] for e in arrivals]==['align','low','up','down','back','resume'] and
        any(e[1]=='joined' and e[0]>end for e in events))
    metrics=dict(run=d.name,patrol=run['passed'],review=valid,peak_error=error(peak),error=error(point),
        true_source=source.tolist(),estimate=point.tolist() if point is not None else None,
        signal_peak_projection=peak.tolist() if peak is not None else None,
        trigger=start,confirmed=end,samples=len(rows),max_gap=float(np.diff(rows[:,0]).max()),
        mass_error=float(g['mass_error']),divergence=float(g['divergence']),grid=g['c'].shape,
        spacing=float(g['h']),wind=g['wind'].tolist())
    metrics['passed']=bool(run['passed'] and valid and error(point)<.5 and metrics['max_gap']<.5 and metrics['mass_error']<1e-6)
    (target/'verification.json').write_text(json.dumps(metrics,indent=2))
    print(metrics,flush=True)
    if not (target/'observations.json').exists():return False
    c=g['c'];ijk=np.argwhere(c>.002)
    field=np.c_[g['origin']+(ijk+.5)*g['h'],c[tuple(ijk.T)]]
    solid=np.argwhere(g['solid'])
    lo=g['origin']+solid.min(0)*g['h'];hi=g['origin']+(solid.max(0)+1)*g['h']
    payload=dict(metrics=metrics,run=run,series=rows.round(5).tolist(),box=[lo.tolist(),hi.tolist()],
        field=field.round(5).tolist(),segments=json.loads((target/'observations.json').read_text())['segments'])
    page=Path('volume_view.html').read_text().replace('/*LIB*/',Path('web/vendor/three.js').read_text().replace('</script','<\\/script'))
    (target/'Review.html').write_text(page.replace('/*DATA*/',json.dumps(payload,allow_nan=False)))
    return metrics['passed']

if __name__=='__main__':
    d,target=map(Path,sys.argv[1:3])
    if '--reuse' not in sys.argv:evaluate(d,target)
    report(target,[target])
    (target/'Review.html').replace(target/'Flight.html')
    sys.exit(0 if export(d,target) else 2)
