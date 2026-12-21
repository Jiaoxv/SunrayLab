"""Post-flight evidence for cloud steering, gas packets and benchmark coverage."""
import sys,json,csv,shutil
from pathlib import Path
import numpy as np

def audit(folder,dest):
    events=json.loads((folder/'events.json').read_text())
    portals=[r for _,tag,r,_ in events if tag=='portal']
    nav=folder/'navigation.csv'
    with nav.open() as f:rows=list(csv.DictReader(f))
    shutil.copy2(nav,dest/'navigation.csv')
    legs={}
    for name in dict.fromkeys(r['label'] for r in rows):
        group=[r for r in rows if r['label']==name]
        def series(key):return np.asarray([float(r[key]) for r in group])
        legs[name]=dict(samples=len(group),changes=int(np.count_nonzero(series('offset'))),
            min_clearance=float(series('clearance').min()),max_age=float(series('age').max()),
            max_step=float(np.hypot(series('step_x'),series('step_y')).max()))
    desired={'nw_search','nw','north_entry','ne','east_entry','ne_back','north_back','west_back','home'}
    complete=desired.issubset(legs) and len(portals)==2
    valid=all(v['max_age']<.34 and v['min_clearance']>=.64 and v['max_step']<=.811 for v in legs.values())
    wind={}
    for side in ('west','north','east'):
        if not (folder/side/'wind_packets.csv').exists():continue
        a=np.loadtxt(folder/side/'wind_packets.csv',delimiter=',',skiprows=1)
        m=json.loads((folder/side/'gas.json').read_text())
        wind[side]=dict(samples=len(a),arrival_delay_ms=float(np.mean(a[:,1]-a[:,0])*1000),
                        errors=m['errors'],**m['gusts'])
    result=dict(run=folder.name,portals=portals,legs=legs,nav_verified=complete and valid,
        holds=sum(tag=='nav_hold' for _,tag,_,_ in events),wind=wind)
    (dest/'cloud.json').write_text(json.dumps(result,indent=2))
    print(result['nav_verified'],len(rows),sum(a['changes'] for a in legs.values()))
    return result
if __name__=='__main__':audit(*map(Path,sys.argv[1:]))
