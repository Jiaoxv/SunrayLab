"""Private Sunray SITL only. ENU coordinates in the Gazebo map."""
import os,sys,time
sys.path.append("/usr/lib/python3/dist-packages")
import rospy
import numpy as np
from pathlib import Path
from std_msgs.msg import Float32
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Imu,PointCloud2
from nav_msgs.msg import Odometry
from mavros_msgs.msg import State
from mavros_msgs.srv import SetMode,CommandBool
import json,csv
from scipy.spatial.transform import Rotation

assert os.environ['ROS_MASTER_URI']=='http://127.0.0.1:11806'
assert Path.cwd().parent==Path.home()/'sunray-lab' and Path.cwd().name.startswith('fleet-')
assert 'Simulator connected on TCP port 4560' in Path(os.environ['RUN_LOG'],'vehicle.log').read_text()
rospy.init_node('sunray_sitl_patrol')
for _ in range(200):
    if rospy.has_param("/mavros/fcu_url"):break
    time.sleep(.1)
assert rospy.get_param('/use_sim_time') and rospy.get_param('/mavros/fcu_url')=='udp://127.0.0.1:14540@127.0.0.1:14580'
now=rospy.get_time
home=np.array([-3.2,-6.3,.041])
target=home+[0,0,1.]
def vec(p):return np.array([p.x,p.y,p.z])
def pose(x):
    m=PoseStamped()
    m.header.frame_id='map'
    m.header.stamp=rospy.Time.now()
    m.pose.position.x,m.pose.position.y,m.pose.position.z=x
    m.pose.orientation.w=1
    return m
data={}
def sub(name,typ):
    return rospy.Subscriber('/mavros/'+name,typ,lambda m:data.update({name:m}),queue_size=1)
subs=[sub('state',State),sub('local_position/odom',Odometry),sub('imu/data',Imu)]
def state():return data['state']
def fused(m):
    data['body']=(m.pose,None,m.header.stamp.to_sec())
subs.append(rospy.Subscriber('/district/pose',PoseStamped,fused,queue_size=1))
subs.append(rospy.Subscriber('/district/forward',Float32,lambda m:data.update({'range':m.data}),queue_size=1))
def pos():return vec(data['body'][0].position)
setpoint=rospy.Publisher('/mavros/setpoint_position/local',PoseStamped,queue_size=2)
mode=rospy.ServiceProxy('/mavros/set_mode',SetMode)
arm=rospy.ServiceProxy('/mavros/cmd/arming',CommandBool)
def tick(ev):
    if "body" in data and now()-data["body"][2]<.25 and "local_position/odom" in data:
        local=vec(data["local_position/odom"].pose.pose.position)
        setpoint.publish(pose(target-home+np.clip(local+home-pos(),-.18,.18)))
timer=rospy.Timer(rospy.Duration(.04),tick)
def wait(test,limit):
    start=now()
    while not test():
        if now()-start>limit:raise TimeoutError(str(data.get('state')))
        rospy.sleep(.1)
def launch():
    wait(lambda:all(k in data for k in ("body","range","state","imu/data","local_position/odom")) and state().connected and now()>12,50)
    rospy.sleep(2)
    print('ODOM',vec(data['local_position/odom'].pose.pose.position),'IMU',data['imu/data'].orientation)
    for i in range(12):
        print(now(),state().mode,pos())
        if state().armed and state().mode=='OFFBOARD':break
        if state().mode!='OFFBOARD':print(mode(0,'OFFBOARD'))
        else:print(arm(True))
        rospy.sleep(1.5)
    wait(lambda:state().armed and pos()[2]>.9,14)
    rospy.sleep(4)
    samples=[]
    for i in range(30):
        samples.append(pos())
        rospy.sleep(.1)
    print('HOVER',np.mean(samples,0),np.std(samples,0))
    np.savetxt('hover.csv',samples,delimiter=',')
    assert np.max(np.abs(np.mean(samples,0)-target))<.24
def land():
    print('LAND',now(),pos())
    print(mode(0,'AUTO.LAND'))
    wait(lambda:not state().armed and 0.0<pos()[2]<.105,22)
    print('DISARMED',pos())
from geometry import detect_pole,clearance,detour
from traj_utils.msg import Bspline
from scipy.interpolate import BSpline
from sensor_msgs.point_cloud2 import read_points
from wall_gas import inspect
from gazebo_msgs.srv import SpawnModel
events=[]
trace=[]
curves=[]
used=0
pole=None
goalpub=rospy.Publisher('/goal_1',PoseStamped,queue_size=1)
def event(name,*args):
    e=[now(),name,*args]
    events.append(e)
    print(*e,flush=True)
    Path('events.json').write_text(json.dumps(events,indent=2))
def cloud(m):
    global pole
    if pole is not None:return
    a=np.array(list(read_points(m,field_names=('x','y','z'),skip_nans=True))).reshape(-1,3)
    c=detect_pole(a)
    if c is not None:
        pole=c
        print('DETECTED',now(),pole)
def spline(m):
    pts=np.array([vec(v) for v in m.pos_pts])
    if len(pts)<=m.order or not np.isfinite(pts).all() or len(m.knots)!=len(pts)+m.order+1:return
    stop=np.max(np.linalg.norm(pts-pts[0],axis=1))<1e-5
    curves.append((now(),None if stop else BSpline(m.knots,pts,m.order)))
subs.extend([rospy.Subscriber('/lab/world',PointCloud2,cloud,queue_size=1),
             rospy.Subscriber('/drone_0_planning/bspline',Bspline,spline,queue_size=3)])
def spawn():
    src="""<sdf version="1.6"><model name="workpost"><static>true</static><link name="pole">
    <collision name="body"><geometry><cylinder><radius>0.2</radius><length>4.4</length></cylinder></geometry></collision>
    <visual name="body"><geometry><cylinder><radius>0.2</radius><length>4.4</length></cylinder></geometry>
    <material><ambient>0.95 0.25 0.12 1</ambient><diffuse>0.95 0.25 0.12 1</diffuse></material></visual></link></model></sdf>"""
    r=rospy.ServiceProxy('/gazebo/spawn_sdf_model',SpawnModel)('workpost',src,'',pose([-2.75,-4.85,2.2]).pose,'world')
    if not r.success:raise RuntimeError(r)
    event('inserted',-2.75,-4.85)
    wait(lambda:pole is not None,4)
    event('detection',pole.tolist())
def go(goal,label,collect=False,planner=True):
    global used
    goal=np.array(goal,float)
    path=detour(pos(),goal,pole)
    event('plan',label,[q.tolist() for q in path])
    for k,g in enumerate(path):
        sent=-100;start=now()
        while now()-start<60:
            x=pos();t=now();delta=g-x
            if state().mode!='OFFBOARD' or not state().armed or now()-data['body'][2]>.35:raise RuntimeError('stale pose or lost offboard')
            if x[0]>-1.8 or x[0]<-5.25 or x[2]>5.8 or x[2]<.09:raise RuntimeError('flight envelope')
            if x[2]>.85 and data['range']<.76:raise RuntimeError('depth proximity')
            if pole is not None and np.linalg.norm(x[:2]-pole)<.81:raise RuntimeError('obstacle clearance')
            if collect:trace.append([t,*x])
            stop=bool(planner and curves and curves[-1][1] is None)
            if np.linalg.norm(delta)<.115 and not stop:
                target[:]=g
                event('arrive' if k==len(path)-1 else 'bypass',label,g.tolist(),x.tolist())
                rospy.sleep(.28);break
            if planner and t-sent>3.5:
                msg=pose(g);msg.header.frame_id='world';goalpub.publish(msg);sent=t
            step=delta*min(1.,.49/max(1e-6,np.linalg.norm(delta)))
            step[2]=np.clip(delta[2],-.38,.43)
            if not planner:step[2]=np.clip(delta[2],-.19,.19)
            if stop:
                step[:]=0
            elif planner and curves and curves[-1][0]>=sent-.01:
                ts,b=curves[-1]
                if b is not None:
                    p=b(min(b.t[-b.k-1],b.t[b.k]+t-ts+.78))-x
                    if p@delta>0 and np.linalg.norm(p-step)<.23:
                        step=.48*p+.52*step;used+=1
            if pole is not None and clearance(x,x+step,pole)<.84:raise RuntimeError('blocked step')
            target[:]=x+step
            log.writerow([t,*x,*target,data['range'],label,len(curves),used,int(stop)])
            rospy.sleep(.06)
        else:raise TimeoutError(label)

if __name__=='__main__':
    log=csv.writer(open('flight.csv','w',buffering=1));log.writerow('t,x,y,z,tx,ty,tz,forward,label,splines,used,stop'.split(','))
    try:
        launch()
        go([-3.2,-6.3,2.55],'header')
        go([-3.2,-6.3,4.6],'tap_A')
        go([-3.2,-6.3,2.75],'valve_A')
        if 'dynamic' in sys.argv:spawn()
        go([-3.2,-3.4,2.75],'valve_B',True)
        go([-3.2,-2.,2.75],'valve_C',True)
        full='full' in sys.argv
        if full:
            stations=json.loads(Path('layout.json').read_text())['stations']
            for y,name in zip(stations[3:],'DEF'):
                go([-3.2,y,2.75],'valve_'+name,True)
            # Require two distinct live PCL observation times per inspected riser.
            hits=[set() for _ in stations]
            for row in csv.DictReader(Path('tracks.csv').open()):
                if row['observed']!='1':continue
                if abs(float(row['uz']))<.93 or abs(float(row['r_m'])-.052)>.014:continue
                if abs(float(row['x'])+.63)>.14 or float(row['z'])<2.6:continue
                for i,y in enumerate(stations):
                    if abs(y-float(row['y']))<.15:hits[i].add(row['t_ns'])
            event('support',[len(k) for k in hits])
            if min(map(len,hits))<2:raise RuntimeError('missing vertical support')
        sources=(.98,6.92,11.25) if full else (.98,3.30)
        points,_=inspect(trace,() if 'clean' in sys.argv else sources,full=full)
        event('estimate',points)
        for i,y in enumerate(sorted(points,reverse=True)):
            x=-4.28 if pole is not None and abs(y-pole[1])<1.18 else -3.2
            go([x,y,2.8],'review_'+str(i+1))
        go([-3.2,-6.3,2.75],'return')
        go([-3.2,-6.3,1.],'home')
        go([-3.2,-6.3,.37],'approach',planner=False)
        rospy.sleep(1)
        event('complete',len(curves),used)
    finally:
        if 'state' in data and state().armed:land()


