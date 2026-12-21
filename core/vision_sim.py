import os,rospy
from geometry_msgs.msg import PoseStamped
from gazebo_msgs.msg import ModelStates
assert os.environ['ROS_MASTER_URI']=='http://127.0.0.1:11806'
rospy.init_node('gazebo_external_vision')
assert rospy.get_param('/use_sim_time')
pub=rospy.Publisher('/mavros/vision_pose/pose',PoseStamped,queue_size=1)
last=0
def cb(m):
    global last
    now=rospy.Time.now()
    if now.to_sec()-last<.025 or 'uav1' not in m.name:return
    last=now.to_sec()
    msg=PoseStamped()
    msg.header.frame_id='map'
    msg.header.stamp=now
    msg.pose=m.pose[m.name.index('uav1')]
    msg.pose.position.x-=.5
    msg.pose.position.y-=.6
    msg.pose.position.z-=.041
    pub.publish(msg)
rospy.Subscriber('/gazebo/model_states',ModelStates,cb,queue_size=1)
rospy.spin()

