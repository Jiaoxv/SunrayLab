"""Private Sunray SITL only. ENU coordinates relative to the launch pad."""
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
home=np.array([0.,0.,.041])
heading=0.
target=home+[0,0,1.]
def vec(p):return np.array([p.x,p.y,p.z])
def pose(x):
    m=PoseStamped()
    m.header.frame_id='map'
    m.header.stamp=rospy.Time.now()
    m.pose.position.x,m.pose.position.y,m.pose.position.z=x
    m.pose.orientation.z=np.sin(heading/2);m.pose.orientation.w=np.cos(heading/2)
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
    wait(lambda:not state().armed and 0.0<pos()[2]<.105,32)
    print('DISARMED',pos())
log=csv.writer(open('flight.csv','w',buffering=1))
log.writerow('t,x,y,z,tx,ty,tz,forward,label,splines,used,stop'.split(','))
events=[]
def event(name,label):
    events.append([now(),name,label,pos().tolist()])
    Path('events.json').write_text(json.dumps(events,indent=1))
    print(round(now(),2),name,label,pos().round(3),flush=True)
def check():
    if not state().armed or state().mode!='OFFBOARD' or now()-data['body'][2]>.35:raise RuntimeError('lost odometry or mode')
    if data['range']<.58:raise RuntimeError('near obstacle')
    if np.any(abs(pos())>[34,24,5]):raise RuntimeError('envelope')
def go(label,x,y,z,speed=.81):
    g=np.array([x,y,z]);t=now()
    event('plan',label)
    while now()-t<95:
        check()
        e=g-pos()
        if label!='approach' and pos()[2]<.52:raise RuntimeError('low altitude')
        step=np.clip(e,-speed,speed)
        step[2]=np.clip(e[2],-.35,.42)
        if label=='approach':step[2]=np.clip(e[2],-.19,.19)
        target[:]=pos()+step
        log.writerow([now(),*pos(),*target,data['range'],label,0,0,0])
        if np.linalg.norm(e)<.17:
            target[:]=g;event('arrive',label);rospy.sleep(.55);return
        rospy.sleep(.07)
    raise TimeoutError(label)
def rotate(angle):
    global heading
    for a in np.linspace(heading,angle,65):
        check();heading=a;rospy.sleep(.065)
    rospy.sleep(1.2);event('turn',float(angle))
def run():
    launch()
    go('west_start',0,0,2.8)
    go('west',0,13,2.8)
    go('nw_low',0,14,1.05)
    go('nw',0,17.78,1.05,.48)
    rotate(-np.pi/2)
    go('north_entry',5,17.78,1.05,.43)
    go('north_start',6,19.5,2.35)
    go('north',21.6,19.5,2.35)
    go('north_exit',22.5,17.78,1.05)
    go('ne',28,17.78,1.05,.43)
    rotate(-np.pi)
    go('east_entry',28,13.3,1.05,.48)
    go('east_start',28,12.6,2.8)
    go('east',28,0,2.8)
    go('east_return',28,12.6,2.8)
    go('ne_low',28,13.3,1.05)
    go('ne_back',28,17.78,1.05,.48)
    rotate(-np.pi/2)
    go('north_back',0,17.78,1.05,.62)
    rotate(0.)
    go('west_back',0,13,1.05,.48)
    go('home',0,0,1.05)
    go('approach',0,0,.37,.19)
    rospy.sleep(1)
    event('complete','loop')
try:run()
finally:
    if 'state' in data and state().armed:land()
