"""Scoring only. Never publishes."""
import rospy,csv
from gazebo_msgs.msg import ModelStates
rospy.init_node('score_only')
f=open('reference.csv','w',buffering=1);log=csv.writer(f)
log.writerow(['t','x','y','z','qx','qy','qz','qw'])
last=0
def sample(m):
    global last
    t=rospy.get_time()
    if t-last<.018 or 'uav1' not in m.name:return
    last=t;p=m.pose[m.name.index('uav1')]
    q=p.orientation
    log.writerow([t,p.position.x,p.position.y,p.position.z,q.x,q.y,q.z,q.w])
rospy.Subscriber('/gazebo/model_states',ModelStates,sample,queue_size=1)
rospy.spin()

