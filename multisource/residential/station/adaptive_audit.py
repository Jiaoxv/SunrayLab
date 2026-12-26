"""Independent trajectory, decision provenance and synthetic review audit."""
from loop_audit import check
import numpy as np
from pathlib import Path
import sys,json

def audit(folder):
    rep=check(folder)
    events=json.loads((folder/'events.json').read_text())
    alerts=json.loads((folder/'alerts.json').read_text()) if (folder/'alerts.json').exists() else []
    stats=[]
    for a in alerts:
        side=a['side'];record=json.loads((folder/side/'gas.json').read_text())
        visits=[e for e in events if e[1]=='arrive' and str(e[2]).startswith('review_'+side)]
        axis=0 if side=='north' else 1
        deviations=[abs(e[3][axis]-p[axis]) for p,e in zip(reversed(a['points']),visits)]
        stats.append(dict(side=side,found=len(a['points']),visits=len(visits),
            errors=record['errors'],along_track=deviations))
    moves=[e[2] for e in events if e[1]=='advance']
    turns=[e[2] for e in events if e[1]=='elbow']
    high=[row for row in rep['legs'] if row['label'] in ('west_high','east_high')]
    rep.update(reviews=stats,reviewed=sum(r['visits'] for r in stats),advances=len(moves),
               elbows=turns,upper_passes=len(high))
    rep['integrated']=bool(rep['continuous'] and len(high)==2 and all(row['actual'][2]>6 for row in high)
        and len(turns)==2 and len(moves)>0 and all(m['y']<=m['hi']-.25 for m in moves)
        and len(stats)==3 and all(s['errors'] is not None and s['found']==s['visits'] and
        max(s['along_track'] or [0])<.3 for s in stats))
    (folder/'adaptive.json').write_text(json.dumps(rep,indent=2))
    return rep
if __name__=='__main__':
    rep=audit(Path(sys.argv[1]));print({k:v for k,v in rep.items() if k!='legs'})
