from collections import deque
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from geometry_msgs.msg import PoseStamped
from traj_utils.msg import Bspline
from scene import Scene,read,ROOT,dump
import numpy as np
from scipy.interpolate import BSpline
from scipy.spatial.transform import Rotation
from scipy.cluster.hierarchy import fclusterdata
from sensor_msgs.point_cloud2 import read_points,create_cloud_xyz32
from std_msgs.msg import Header
from planner import review_points
from egress import safe_route
from bridge import records,supported
from gas import simulate,evaluate
from joint_fit import estimate
from scene import clearance
def execute(dynamic, data, subs, target, home, now, vec, pose, pos, state):
    # Flight state is shared with the fixed-rate setpoint publisher in patrol.py.
    # Lidar feedback defines the obstacle map. The known pipe only supplies goals.
    scene=Scene(read(ROOT/'config/scene.json'))
    c=scene.c
    world=rospy.Publisher('/lab/world',PointCloud2,queue_size=1)
    scans=rospy.Publisher('/lab/scans',PointCloud2,queue_size=1)
    odom=rospy.Publisher('/lab/odom',Odometry,queue_size=2)
    goal=rospy.Publisher('/goal_1',PoseStamped,queue_size=1)
    frames=deque(maxlen=18)
    obs=[];clouds={};curves=[];events=[];rows=[]
    def event(*args):
        events.append([now(),*args]);print(round(now(),2),*args)
        dump('events.json',events)
    def lidar(m):
        # 90-degree virtual pitch, then body rotation. The simulated world is flat.

        b,_,stamp=data['body']
        q=b.orientation
        r=Rotation.from_quat([q.x,q.y,q.z,q.w])
        a=np.array(list(read_points(m,field_names=('x','y','z'),skip_nans=True))).reshape(-1,3)
        a=a[(np.linalg.norm(a,axis=1)>.4)&(np.linalg.norm(a,axis=1)<8)]
        if not len(a):return
        xyz=r.apply(np.c_[a[:,2],a[:,1],-a[:,0]]+[.036,-.0155,.175])+vec(b.position)
        low=xyz[(xyz[:,2]>.012)&(xyz[:,2]<.085)]
        high=xyz[(xyz[:,2]>.24)&(xyz[:,2]<1.52)]
        frames.append(low)
        if len(high):
            world.publish(create_cloud_xyz32(Header(frame_id='world',stamp=rospy.Time.now()),high.tolist()))
        if len(high)>6:
            xy=high[::max(1,len(high)//450),:2]
            labels=fclusterdata(xy,.125,criterion='distance')
            for j in set(labels):
                pts=xy[labels==j]
                if len(pts)<7:continue
                center=np.linalg.lstsq(np.c_[2*pts,np.ones(len(pts))],(pts**2).sum(1),rcond=None)[0][:2]
                rad=np.linalg.norm(pts-center,axis=1)
                if .13<rad.mean()<.17 and rad.std()<.01 and all(np.linalg.norm(center-o[:2])>.1 for o in obs):
                    obs.append(np.r_[center,.15])
                    print('SCAN',stamp,obs[-1])
    def curve(m):
        pts=np.array([vec(p) for p in m.pos_pts])
        if len(pts)>3 and np.isfinite(pts).all() and len(m.knots)==len(pts)+m.order+1:
            curves.append((now(),BSpline(m.knots,pts,m.order)))
    subs.extend([rospy.Subscriber('/uav1/livox/lidar',PointCloud2,lidar,queue_size=1),
                 rospy.Subscriber('/drone_0_planning/bspline',Bspline,curve,queue_size=1)])
    start=now();last=-1;used=0
    def publish():
        nonlocal last
        b,v,_=data['body']
        o=Odometry();o.header.frame_id='world';o.header.stamp=rospy.Time.now()
        o.pose.pose=b;o.twist.twist=v;odom.publish(o)
        if now()-last>.45 and len(frames)>=4:
            last=now()
            cloud=np.vstack(list(frames))
            clouds[str(len(clouds))]=cloud
            scans.publish(create_cloud_xyz32(Header(frame_id='map',stamp=rospy.Time.now()),cloud.tolist()))
    for i in range(24):publish();rospy.sleep(.1)
    def go(g,phase):
        nonlocal used
        path=[];count=-1;begin=now();sent=0
        while now()-begin<32:
            publish()
            x=pos();t=now()
            if not state().armed or state().mode!='OFFBOARD' or not .55<x[2]<1.6:raise RuntimeError((state(),x))
            rows.append([t,*x,*target,phase,len(obs),len(curves),used])
            if np.linalg.norm(g-x[:2])<.095:
                event('arrive',phase,g.tolist(),x.tolist());return
            if count!=len(obs) or not path:
                count=len(obs)
                path=safe_route(x[:2],g,np.array(obs))
                event('route',phase,count,[a.tolist() for a in path])
                sent=0
            if len(path)>1 and np.linalg.norm(path[0]-x[:2])<.088 and all(np.linalg.norm(x[:2]-q[:2])>=q[2]+.25 for q in obs):
                path.pop(0);sent=0
            if not sent or t-sent>3:
                msg=pose([*path[0],1]);msg.header.frame_id='world'
                goal.publish(msg);sent=t
            d=path[0]-x[:2]
            step=d*min(1,.34/np.linalg.norm(d))
            # Use fresh, forward EGO predictions close to the visibility-graph step.
            if curves and curves[-1][0]>=sent-.01:
                ts,b=curves[-1]
                p=b(min(b.t[-b.k-1],b.t[b.k]+t-ts+.7))[:2]-x[:2]
                if np.dot(p,d)>0 and np.linalg.norm(p-step)<.22:
                    step=.55*p+.45*step;used+=1
            target[:]=np.r_[x[:2]+step,1.]
            rospy.sleep(.08)
        raise TimeoutError(str(g))
    try:
        for i,g in enumerate(scene.p):
            go(g,0)
            if i==1 and "branch" in c:
                go(np.array(c["branch"][1]),0)
                go(g,0)
            if dynamic and i==2:
                from gazebo_msgs.srv import SpawnModel
                import xml.etree.ElementTree as ET
                model=ET.parse('sunray.world').find(".//model[@name='obstacle_1']")
                model.set('name','extra');model.remove(model.find('pose'))
                resp=rospy.ServiceProxy('/gazebo/spawn_sdf_model',SpawnModel)('extra','<sdf version="1.6">'+ET.tostring(model,encoding='unicode')+'</sdf>','',pose([3.3,1.5,.75]).pose,'world')
                if not resp.success:raise RuntimeError(resp)
                event('spawn',3.3,1.5)
        target[:]=np.r_[scene.p[-1],1.]
        a=np.array(rows);t=a[:,0];probe=a[:,1:4]+c['gas_offset_body_m']
        y=simulate(scene,t,probe,np.random.default_rng(c['seed']),c['source_arcs'],c['strength'])
        np.savetxt('gas.csv',np.c_[t,probe,y],delimiter=',',header='t,x,y,z,synthetic')
        ids=supported(scene,records('tracks.csv'))
        event('support',ids,len(clouds),len(curves),used)
        fit=estimate(scene,t,probe,y,ids) if ids else dict(arcs_m=[])
        reviews=review_points(scene,dict(fit,strength=np.ones(len(fit['arcs_m']))),obs)
        event('estimate',fit,[p.tolist() for p in reviews])
        for g in reviews[::-1]:go(g,1)
        go(home[:2],2)
        actual=np.array(rows)
        margin=clearance(actual[:,1:3],scene.obs,.15)
        if dynamic:
            spawn=next(e[0] for e in events if e[1]=='spawn')
            margin=min(margin,clearance(actual[actual[:,0]>=spawn,1:3],np.array([[3.3,1.5,.15]]),.15))
        dump('report.json',dict(dynamic=dynamic,segments=ids,fit=fit,score=evaluate(scene,fit,c['source_arcs']),reviews=len(reviews),posts=obs,splines=len(curves),used=used,margin=margin,elapsed=now()-start))
    finally:
        np.savetxt('flight.csv',rows,delimiter=',',header='t,x,y,z,tx,ty,tz,phase,posts,splines,used')
        np.savez_compressed('clouds.npz',**clouds)

