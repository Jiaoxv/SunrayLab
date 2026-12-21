"""Sim-only acceptance: exercise the vendor MID-360 plugin and EGO curve output.
Static test mount, not an autopilot, no arming or MAVROS control interfaces.
"""
from pathlib import Path
import sys,os,time,json
from xml.etree import ElementTree as ET
home=Path.home()/'sunray-lab'
vendor=home/'Sunray'
models=vendor/'Simulation/sunray_simulator/models'
def scene():
    from copy import deepcopy
    doc=ET.parse('scanned.world')
    w=doc.find('world')
    w.remove(w.find("model[@name='patrol']"))
    body=ET.parse(models/'drone_models/sunray150_with_mid360/sunray150_with_mid360.sdf').getroot().find('model')
    for v in list(body):
        if v.tag!='link' or v.get('name')!='base_link':body.remove(v)
    ET.SubElement(body,'static').text='true'
    ET.SubElement(body,'pose').text='0.5 0 1 0 0 0'
    link=body.find('link')
    for v in list(link):
        if v.tag in ['sensor','visual']:link.remove(v)
    lidar=ET.parse(models/'sensor_models/livox_mid360/livox_mid360.sdf').find(".//sensor[@name='laser_livox']")
    lidar.find('pose').text='0.036 -0.0155 0.175 0 0 0'
    lidar.find('plugin/ros_topic').text='lab/mid360'
    link.append(lidar)
    w.append(body)
    doc.write('rig.world',encoding='utf-8',xml_declaration=True)
    plan=ET.parse(vendor/'General_Module/sunray_planner_utils/launch/sunray_ego_single_mid360.launch').getroot()
    # Use the official planner node only. Its output remains in a private ROS master.
    for v in list(plan):
        if v.tag=='group' or (v.tag=='node' and v.get('type')!='ego_planner_node'):plan.remove(v)
    plan.find("arg[@name='odom_topic']").set('default','/lab/odom')
    plan.find("arg[@name='global_pointcloud_topic']").set('default','/lab/world')
    plan.find("node/param[@name='fsm/realworld_experiment']").set('value','false')
    ET.ElementTree(plan).write('ego.launch',encoding='utf-8')
def run():
    import rospy,math
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs.point_cloud2 import create_cloud_xyz32,read_points
    from std_msgs.msg import Header
    from traj_utils.msg import Bspline
    rospy.init_node('sim_rig_audit')
    cloud=rospy.Publisher('/lab/world',PointCloud2,queue_size=1)
    pose=rospy.Publisher('/lab/odom',Odometry,queue_size=2)
    goal=rospy.Publisher('/goal_1',PoseStamped,queue_size=1)
    samples=[];splines=[];subs={}
    def receive(msg):
        pts=[(x+.536,y-.0155,z+1.175) for x,y,z in read_points(msg,field_names=('x','y','z'),skip_nans=True)
             if .16<x*x+y*y+z*z<64]
        if len(pts)<3:return
        samples.append(len(pts))
        if len(samples)==1:Path('ray_hits.json').write_text(json.dumps(pts))
        cloud.publish(create_cloud_xyz32(Header(stamp=rospy.Time.now(),frame_id='world'),pts))
    def spline(msg):
        pts=[[p.x,p.y,p.z] for p in msg.pos_pts]
        if len(pts)>=4 and all(math.isfinite(x) for p in pts for x in p):splines.append(pts)
    listener=rospy.Subscriber('/drone_0_planning/bspline',Bspline,spline)
    start=time.monotonic();last=-10
    while time.monotonic()-start<65 and not rospy.is_shutdown():
        dt=time.monotonic()-start
        if int(dt*20)%10==0:
            for topic,kind in rospy.get_published_topics():
                if kind=='sensor_msgs/PointCloud2' and topic not in subs and ('mid360' in topic or 'livox' in topic or 'lidar' in topic):
                    subs[topic]=rospy.Subscriber(topic,PointCloud2,receive,queue_size=1)
        od=Odometry();od.header.stamp=rospy.Time.now();od.header.frame_id='world'
        od.pose.pose.position.x=.5;od.pose.pose.position.z=1.;od.pose.pose.orientation.w=1;pose.publish(od)
        if len(samples)>=5 and dt-last>6 and goal.get_num_connections() and cloud.get_num_connections() and pose.get_num_connections():
            target=PoseStamped();target.header=od.header;target.pose.position.x=1.45;target.pose.position.z=1.;target.pose.orientation.w=1
            goal.publish(target);last=dt
        if len(samples)>=12 and splines:break
        time.sleep(.05)
    data=dict(topics=list(subs),non_empty_frames=len(samples),points=samples[:20],valid_splines=len(splines),first_control_points=splines[:1],goal_xyz=[1.45,0,1],goal_sent=last>=0)
    Path('rig.json').write_text(json.dumps(data,indent=2));print(data)
    if not (len(samples)>=12 and splines and last>=0 and any(max(p[0] for p in curve)>1 for curve in splines)):sys.exit(1)
if __name__=='__main__':scene() if sys.argv[1]=='scene' else run()
