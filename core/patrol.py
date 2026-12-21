"""Private Sunray SITL only. ENU coordinates in the Gazebo map."""
import os,sys,time
sys.path.append("/usr/lib/python3/dist-packages")
import rospy
import numpy as np
from pathlib import Path
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Imu,PointCloud2
from nav_msgs.msg import Odometry
from mavros_msgs.msg import State
from mavros_msgs.srv import SetMode,CommandBool
from scene import Scene,read,dump,ROOT
from scipy.spatial.transform import Rotation
from traj_utils.msg import Bspline
assert os.environ['ROS_MASTER_URI']=='http://127.0.0.1:11806'
assert Path.cwd().parent==Path.home()/'sunray-lab' and Path.cwd().name.startswith('fleet-')
assert 'Simulator connected on TCP port 4560' in Path(os.environ['RUN_LOG'],'vehicle.log').read_text()
rospy.init_node('sunray_sitl_patrol')
for _ in range(200):
    if rospy.has_param("/mavros/fcu_url"):break
    time.sleep(.1)
assert rospy.get_param('/use_sim_time') and rospy.get_param('/mavros/fcu_url')=='udp://127.0.0.1:14540@127.0.0.1:14580'
now=rospy.get_time
home=np.array([.5,.6,.041])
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
def real(m):
    if 'uav1' in m.name:
        i=m.name.index('uav1')
        data['body']=(m.pose[i],m.twist[i],now())
subs.append(rospy.Subscriber('/gazebo/model_states',ModelStates,real,queue_size=1))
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
    wait(lambda:len(data)>=4 and state().connected and now()>12,50)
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
if __name__=='__main__':
    from airloop import execute
    try:
        launch()
        if 'smoke' not in sys.argv:execute('dynamic' in sys.argv,data,subs,target,home,now,vec,pose,pos,state)
    finally:
        if 'state' in data and state().armed:land()
