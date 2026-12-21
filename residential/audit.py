"""Evaluate an isolated Gazebo trial after shutdown. This script sends no ROS data."""
from pathlib import Path
import sys,csv,json
import numpy as np
from scipy.optimize import linear_sum_assignment
from geometry import clearance

def loadcsv(folder,stem):
    return np.genfromtxt(folder/(stem+'.csv'),delimiter=',',skip_header=1)
def read(folder,stem):
    return json.loads((folder/(stem+'.json')).read_text())
def at(r,t):
    return np.stack([np.interp(t,r[:,0],v) for v in r[:,1:4].T],axis=-1)
def audit(folder):
    f,r=[loadcsv(folder,k) for k in ('fusion','reference')]
    events=read(folder,'events')
    report=read(folder,'gas_report')
    flight=list(csv.DictReader((folder/'flight.csv').read_text().splitlines()))
    ground=(folder/'vehicle.log').read_text(errors='replace')
    action=(folder/'task.log').read_text(errors='replace')
    plans=(folder/'ego.log').read_text(errors='replace')
    t=f[:,0];truth=at(r,t)
    diff=f[:,1:4]-truth
    err=np.linalg.norm(diff,axis=1)
    rmse=np.sqrt(np.mean(err**2))
    names=[v[2] for v in events if v[1]=='arrive']
    arrivals=[dict(label=v[2],time=v[0],goal=v[3],estimate=v[4],actual=at(r,v[0]).tolist(),distance=float(np.linalg.norm(at(r,v[0])-v[3]))) for v in events if v[1]=='arrive']
    clearance_wall=-r[:,1].max()-.85-.15
    post=[e for e in events if e[1]=='inserted']
    gap=delay=None
    if post:
        start,_,x,y=post[0]
        postpos=np.array([x,y])
        stroke=r[r[:,0]>=start,1:3]
        gap=min(clearance(a,b,postpos) for a,b in zip(stroke,stroke[1:]))-.2-.15
        delay=next(e[0]-start for e in events if e[0]>=start and e[1]=='plan')
    full='valve_F' in names
    ys=read(folder,'layout')['stations'][:6 if full else 3]
    letters='ABCDEF'[:len(ys)]
    axes=[]; counts={};radii=[];horizontal=0
    for row in csv.DictReader((folder/'tracks.csv').read_text().splitlines()):
        if row['observed']!='1':continue
        a=np.array([float(row[k]) for k in 'x y z'.split()])
        u=np.array([float(row[k]) for k in 'ux uy uz'.split()])
        radius=float(row['r_m']);length=float(row['length_m'])
        if abs(a[0]+.63)>.14 or length<.22:continue
        if abs(u[2])>.93 and abs(radius-.052)<.014 and a[2]>2.6:
            idx=np.argmin(abs(np.array(ys)-a[1]))
            if abs(ys[idx]-a[1])>.15:continue
            label=letters[idx]
            counts[label]=counts.get(label,0)+1;radii.append(radius)
        elif abs(u[1])>.93 and abs(a[2]-2.5)<.15 and abs(radius-.073)<.015:
            label='header';horizontal+=1
        else:continue
        axes.append([row['t_ns'],row['id'],label,*(a-u*length/2),*(a+u*length/2),radius])
    with (folder/'axes.csv').open('w',newline='') as file:
        w=csv.writer(file);w.writerow('t_ns,id,label,x0,y0,z0,x1,y1,z1,radius'.split(','));w.writerows(axes)
    goals=np.array(report['truth'])
    predicted=np.array(report['fit']['arcs_m'])
    cost=abs(goals[:,None]-predicted)
    i,j=linear_sum_assignment(cost)
    hits=cost[i,j];hits=hits[hits<=.25]
    use=int(flight[-1]['used']);splines=int(flight[-1]['splines'])
    nr=sum(n.startswith('review_') for n in names)
    expected=['header','tap_A']+['valve_'+key for key in letters]+['review_'+str(i+1) for i in range(len(goals))]+['return','home','approach']
    # Count upward rebound after the first near-ground sample on final descent.
    down=r[r[:,0]>=arrivals[-1]['time']]
    contact=down[down[:,3]<.07]
    bounce=float(down[down[:,0]>=contact[0,0],3].max()-.041) if len(contact) else None
    mask=(t>=r[0,0])&(t<=r[-1,0])
    tests=dict(exit=(folder/'exit.txt').read_text().strip()=='0',
        flight=all(x in ground for x in ['Simulator connected','Takeoff detected','Landing detected','Disarmed by landing']) and 'DISARMED' in action,
        sensors=np.isfinite(f[:,6]).sum()>100 and np.isfinite(f[:,9]).sum()>100 and np.isfinite(f[:,10]).sum()>50,
        clock=np.all(np.diff(t)>0) and np.all(np.diff(r[:,0])>0) and np.max(np.diff(t))<.45 and mask.mean()>.99,
        location=np.isfinite(err).all() and rmse<.10 and max(err)<.30 and min(f[:,3])>0,
        waypoints=names==expected and max(x['distance'] for x in arrivals)<.22,
        clearance=clearance_wall>.6 and (not post or gap>.6),
        ego=splines>0 and use>0 and 'EXEC_TRAJ' in plans,
        tracks=horizontal>=2 and all(counts.get(k,0)>=2 for k in letters),
        gas=len(hits)==len(goals)==len(predicted)==nr,landing=bounce is not None and bounce<.12 and abs(r[-1,3]-.041)<.04)
    result=dict(id=folder.name,passed=all(tests.values()),checks=tests,rmse=rmse,axis_rmse=np.sqrt(np.mean(diff**2,axis=0)),p95=np.percentile(err,95),max_error=max(err),
        min_estimated_z=min(f[:,3]),height_after_contact=bounce,final_xyz=r[-1,1:4],home_offset=np.linalg.norm(r[-1,1:3]-[-3.2,-6.3]),
        sources=len(goals),tp=len(hits),fp=len(predicted)-len(hits),fn=len(goals)-len(hits),errors=hits,reviews=nr,
        protective_margin_to_facade=clearance_wall,post_margin=gap,replan_s=delay,
        arrivals=arrivals,lidar=int(f[-1,4]),depth=int(f[-1,5]),peak_z=max(r[:,3]),
        samples=len(f),flight_rows=len(flight),ego_applied=use,splines=splines,
        stop_samples=sum(int(row['stop']) for row in flight),ego_stop='EMERGENCY_STOP' in plans,
        tallies=counts,median_riser_radius=np.median(radii) if radii else None,header_tally=horizontal,
        interval_s=arrivals[-1]['time']-events[0][0],duration=r[-1,0]-r[0,0])
    (folder/'audit.json').write_text(json.dumps(result,default=lambda a:a.tolist(),allow_nan=False,indent=2))
    print(folder.name,tests,'RMSE',rmse,'peak error',max(err),'margin',gap,'contact',bounce)
    return result
if __name__=='__main__':
    sys.exit(0 if audit(Path(sys.argv[1]).resolve())['passed'] else 1)


