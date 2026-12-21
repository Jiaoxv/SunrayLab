"""Check decisions and independent reference errors after the SITL process exits."""
from patrol_audit import verify
from pathlib import Path
import json,sys,numpy as np

def assess(folder,dest):
    m=verify(folder,dest)
    events=json.loads((folder/'events.json').read_text())
    decisions=[]
    for now,tag,d,p in events:
        if tag!='frontier':continue
        axis=d['axis']
        side=('west','north','east')[axis]
        s=float([p[1],p[0],-p[1]][axis])
        end=[d['point'][1],d['point'][0],-d['point'][1]][axis]
        gap=end-s
        applied=[e for e in events if e[0]>now and e[1]=='advance' and e[2]['side']==side]
        prior=[e[2]['y'] for e in events if e[0]<now and e[1]=='advance' and e[2]['side']==side]
        decisions.append(dict(**d,side=side,decision_t=now,progress=s,remaining=gap,
            delay_s=now-d['t'],overrun_m=max(0.,s-d['stop']),prior_goal=prior[-1] if prior else None,
            commanded_limit_before_detection=bool(prior and prior[-1]>=d['limit']-.001),
            next_targets=[e[2]['y'] for e in applied],
            valid_detection=d['stop']<d['limit'] and gap>0 and d['t']<=now))
    visits=m['visit_checks']
    errors=[r['along_reference_to_injected_m'] for r in visits if r['along_reference_to_injected_m'] is not None]
    m['frontiers']=decisions
    m['source_pass_count']=int(sum(e<=.30 for e in errors))
    m['max_source_deviation_m']=max(errors,default=None)
    m['mean_source_deviation_m']=float(np.mean(errors)) if errors else None
    m['gas']={}
    for side in ('west','north','east'):
        if not (folder/side/'gas.json').exists():continue
        data=json.loads((folder/side/'gas.json').read_text())
        m['gas'][side]=dict(wind_std=data['wind_std'],errors=data['errors'])
    m['verified']=bool(m['integrated'] and [r['kind'] for r in decisions]==['corner','corner','drop']
       and all(r['valid_detection'] for r in decisions) and m['source_pass_count']==9
       and m['crossing']['past_obstacle'] and m['crossing']['min_center_distance_m']>.25)
    m['all_endpoints_sensor_limited']=len(decisions)==3 and all(not r['commanded_limit_before_detection'] for r in decisions)
    (dest/'exploration.json').write_text(json.dumps(m,indent=2))
    return m
if __name__=='__main__':
    m=assess(Path(sys.argv[1]),Path(sys.argv[2]))
    print({k:m[k] for k in ['verified','frontiers','source_pass_count','max_source_deviation_m','mean_source_deviation_m','rmse_m','p95_m','peak_m','home_xy_m','crossing']})
