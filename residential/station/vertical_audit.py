"""Check whether detected vertical candidates resulted in completed sweeps."""
import json,sys
from pathlib import Path
from coverage_report import report
from topology import replay
from network_audit import save

def verify(events,legs):
    plans=[]
    for t,tag,decision,_ in events:
        if tag!='vertical':continue
        side=decision['side']
        passes=decision['passes']
        rows=[r for r in legs if r['label'] in (side+'_mid_scan',side+'_high')]
        actual=[r['actual'][2] for r in rows]
        valid=(len(rows)==len(passes) and
               all(r['t']>t and abs(r['actual'][2]-h)<.25 for r,h in zip(rows,passes)))
        plans.append(dict(side=side,t=t,risers=len(decision['risers']),requested=passes,
                          reached=actual,matched=valid))
    return plans

def audit(folder,dest,base=None):
    events=json.loads((folder/'events.json').read_text())
    m=json.loads((dest/'exploration.json').read_text())
    plans=verify(events,m['legs'])
    shadow=replay(folder)
    (dest/'topology.json').write_text(json.dumps(shadow,indent=2))
    save(folder,dest)
    report(dest,base)
    checks=dict(plans=plans,flight_verified=m['verified'],shadow_only=shadow,
                vertical_verified=len(plans)==3 and len({p['side'] for p in plans})==3 and
                all(p['matched'] for p in plans) and sum(p['risers'] for p in plans)==12)
    (dest/'vertical.json').write_text(json.dumps(checks,indent=2))
    page=dest/'Report.html'
    if page.exists() and 'Coverage.html' not in page.read_text():
        with page.open('a') as f:f.write('<p><a href="Coverage.html">查看管段可见率与补扫结果 ↗</a></p>')
    print(checks)
if __name__=='__main__':audit(*map(Path,sys.argv[1:]))
