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
    wait(lambda:not state().armed and pos()[2]<.1,22)
    print('DISARMED',pos())
def go(goal,label):
    start=now();goal=np.array(goal,float)
    while now()-start<32:
        x=pos();d=goal-x
        if state().mode!='OFFBOARD' or not state().armed or now()-data['body'][2]>.35:raise RuntimeError('stale pose or lost offboard')
        if data['range']<1.05 or x[0]>-1.8 or x[2]>5.8:raise RuntimeError('envelope')
        if np.linalg.norm(d)<.11:
            print('ARRIVE',now(),label,x)
            target[:]=goal;rospy.sleep(.35);return
        target[:]=x+d*min(1,.44/np.linalg.norm(d))
        log.writerow([now(),*x,*target,data['range'],label])
        rospy.sleep(.06)
    raise TimeoutError(label)
if __name__=='__main__':
    log=csv.writer(open('flight.csv','w',buffering=1));log.writerow('t,x,y,z,tx,ty,tz,forward,label'.split(','))
    try:
        launch()
        go([-3.2,-6.3,2.55],'header')
        go([-3.2,-6.3,4.6],'tap_A')
        go([-3.2,-6.3,2.75],'valve_A')
        go([-3.2,-3.4,2.75],'valve_B')
        go([-3.2,-2.,2.75],'valve_C')
        go([-3.2,-6.3,2.75],'return')
        go([-3.2,-6.3,1.],'home')
    finally:
        if 'state' in data and state().armed:land()
