"""Closed-loop kinematic checks of the local planner with moved obstacles."""
import json,sys
from pathlib import Path
from cloud_nav import np,steer

def check():
    rows=[]
    for yaw in np.arange(4)*np.pi/2:
        R=np.array([[np.cos(yaw),-np.sin(yaw)],[np.sin(yaw),np.cos(yaw)]])
        for y in (0.,.25,-.25,.55,-.55):
            for kind in ('pole','wall','clear'):
                p=np.zeros(2);goal=R@[5.,0.]
                a=np.arange(48)*np.pi/24
                if kind=='pole':obs=np.c_[2.4+.14*np.cos(a),y+.14*np.sin(a)]
                elif kind=='wall':obs=np.c_[0*a+2.4+y,np.linspace(-4.,4.,48)]
                else:obs=np.array([[2.+y,3.+y],[2.-y,-3.+y]])
                obs=obs@R.T
                path=[p.tolist()]
                blocked=False
                for _ in range(150):
                    result=steer(np.c_[obs-p,np.zeros(len(obs))],goal-p,.4)
                    if result is None:
                        blocked=True
                        break
                    p=p+.23*result[0]
                    path.append(p.tolist())
                    if np.linalg.norm(goal-p)<.16:break
                gap=float(np.linalg.norm(np.asarray(path)[:,None,:]-obs,axis=2).min())
                ok=bool(gap>=.63 and (blocked and p@goal<12 if kind=='wall' else np.linalg.norm(goal-p)<.16))
                rows.append(dict(kind=kind,y=y,yaw=yaw,passed=ok,gap=gap,path=path,obstacles=obs.tolist()))
    return rows
if __name__=='__main__':
    rows=check()
    print(len(rows),sum(r['passed'] for r in rows),min(r['gap'] for r in rows))
    Path(sys.argv[1]).write_text(json.dumps(rows))
