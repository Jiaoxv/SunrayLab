"""Isolated Gazebo fixture. No position messages sent to the navigation stack."""
import rospy,os,csv
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import SpawnModel,SetModelState
from geometry_msgs.msg import Pose
assert os.environ['ROS_MASTER_URI']=='http://127.0.0.1:11806'
rospy.init_node('crossing_fixture')
assert rospy.get_param('/use_sim_time')
for srv in ('spawn_sdf_model','set_model_state'):rospy.wait_for_service('/gazebo/'+srv)
spawn=rospy.ServiceProxy('/gazebo/spawn_sdf_model',SpawnModel)
move=rospy.ServiceProxy('/gazebo/set_model_state',SetModelState)
geom='<geometry><box><size>1.05 0.45 3.7</size></box></geometry>'
xml='<sdf version="1.6"><model name="crossing"><static>true</static><link name="panel"><collision name="body">'+geom+'</collision><visual name="screen">'+geom+'<material><ambient>0.12 0.4 0.85 1</ambient><diffuse>0.12 0.4 0.85 1</diffuse></material></visual></link></model></sdf>'
s=ModelState();s.model_name='crossing';s.reference_frame='world'
s.pose.orientation.w=1;s.pose.position.y=5.2;s.pose.position.z=1.85;s.pose.position.x=1.65
r=spawn('crossing',xml,'',s.pose,'world')
if not r.success:raise RuntimeError(r)
log=csv.writer(open('crossing.csv','w',buffering=1));log.writerow(['t','x','y','z'])
rate=rospy.Rate(20)
while not rospy.is_shutdown():
    t=rospy.get_time()
    if t<33:rate.sleep();continue
    s.pose.position.x=max(-4.,1.65-(t-33)*.21)
    if not move(s).success:raise RuntimeError('fixture move')
    log.writerow([t,s.pose.position.x,5.2,1.85])
    if t>60:break
    rate.sleep()
