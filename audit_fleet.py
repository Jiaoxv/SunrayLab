"""Recompute the patrol gates from logs, without importing ROS."""
from pathlib import Path
import json,sys,numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parent/'core'))
from scene import Scene,read,ROOT,clearance,project,dump
from bridge import records,supported
from gas import evaluate
def audit(folder):
    variant=folder/'variant.json'
    s=Scene(read(variant if variant.exists() else ROOT/'config/scene.json'))
    path=s.p.tolist()
    if 'branch' in s.c:path[2:2]=s.c['branch'][::-1]
    n=len(s.c['source_arcs'])
    a=np.loadtxt(folder/'flight.csv',delimiter=',')
    h=np.loadtxt(folder/'hover.csv',delimiter=',')
    report=read(folder/'report.json')
    events=read(folder/'events.json')
    arrivals=[[e[3] for e in events if e[1]=='arrive' and e[2]==i] for i in range(3)]
    v=(folder/'vehicle.log').read_text()
    task=(folder/'task.log').read_text()
    dt=np.diff(a[:,0]);first=a[a[:,7]==0]
    score=evaluate(s,report['fit'],s.c['source_arcs'])
    ids=supported(s,[r for r in records(folder/'tracks.csv') if int(r['t_ns'])*1e-9<=first[-1,0]+1e-6])
    points=a[:,1:3]
    margin=clearance(points,s.obs,.15)
    delay=None
    if report['dynamic']:
        spawn=next(e[0] for e in events if e[1]=='spawn')
        extra=a[:,0]>=spawn
        margin=min(margin,clearance(points[extra],np.array([[3.3,1.5,.15]]),.15))
        delay=next(e[0]-spawn for e in events if e[1]=='route' and e[0]>=spawn and e[3]>a[~extra,8][-1])
    checks=dict(exit=(folder/'exit.txt').read_text().strip()=='0',px4=all(w in v for w in ['Simulator connected','Takeoff detected','Landing detected','Disarmed by landing']),
        mavros='DISARMED' in task and 'OFFBOARD' in task and 'IMU' in task and 'ODOM' in task,
        hover=len(h)>=30 and np.max(h.std(0))<.08 and abs(h[:,2].mean()-1.041)<.15,
        patrol=len(arrivals[0])==len(path) and np.allclose(arrivals[0],path),
        finite=np.isfinite(a).all() and min(dt)>=0,
        clearance=margin>0,obstacles=len(report['posts'])==len(s.obs)+int(report['dynamic']),
        ego=a[-1,9]>0 and a[-1,10]>0,segments=ids==list(range(len(s.l))),
        gas=score['tp']==n and not score['fp'],review=len(arrivals[1])==n,home=arrivals[2]==[[.5,.6]],
        arrival=all(np.linalg.norm(np.subtract(e[3],e[4][:2]))<.095 for e in events if e[1]=='arrive'))
    if 'branch' in s.c:
        branch=Scene(dict(s.c,pipe=s.c['branch'],obstacle_count=0))
        checks['branch']=supported(branch,records(folder/'tracks.csv'))==[0]
    result=dict(checks=checks,passed=all(checks.values()),hover_mean=h.mean(0),hover_std=h.std(0),
        clearance_m=margin,replan_s=delay,patrol_s=first[-1,0]-first[0,0],route_s=a[-1,0]-a[0,0],
        lateral_m=project(first[:,1:3],np.array(path))[0].mean(),ego_steps=int(a[-1,10]),steps=len(a),score=score,segments=ids,
        max_sample_gap_s=max(dt),ego_emergency='EMERGENCY_STOP' in (folder/'ego.log').read_text())
    dump(folder/'audit.json',result)
    print(folder,result)
    return result['passed']
if __name__=='__main__':sys.exit(not all([audit(Path(f)) for f in sys.argv[1:]]))

