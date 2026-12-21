"""Local-only, passive Gazebo/PX4 diagnostics. No flight commands or hardware connection."""
from pathlib import Path
import os,sys,time,math,json,subprocess,socket
import xml.etree.ElementTree as ET

def world():
    model=Path(os.environ['MODEL_ROOT'])/'drone_models/sunray150_with_mid360/sunray150_with_mid360.sdf'
    tree=ET.parse('scanned.world');w=tree.find('world')
    w.remove(w.find("model[@name='patrol']"))
    craft=ET.parse(model).find('model')
    craft.set('name','uav1')
    # Spawn away from the pipe. Omit the RGB channels in the headless smoke test.
    for child in list(craft):
        if child.findtext('uri','').startswith('model://camera_') or child.get('name','').startswith('Monocular_'):craft.remove(child)
    pose=craft.find('pose')
    if pose is None:pose=ET.SubElement(craft,'pose')
    pose.text='0.5 0.6 0.2 0 0 0'
    m=craft.find("plugin[@name='mavlink_interface']")
    for key in ['serialEnabled','hil_mode','hil_state_level']:
        if m.findtext(key)!='false':raise RuntimeError('non-SITL configuration')
    # Some PX4 Classic plugins apply htonl a second time to inet_addr's
    # network-order result on their local TCP bind. Only compensate on that code path.
    code=(Path.home()/'sunray-lab/px4/Tools/simulation/gazebo-classic/sitl_gazebo-classic/src/mavlink_interface.cpp').read_text()
    code=''.join(code.split())
    extra='local_simulator_addr_.sin_addr.s_addr=htonl(mavlink_addr_)' in code and 'mavlink_addr_=inet_addr(' in code
    raw=socket.inet_aton('127.0.0.1')
    m.find('mavlink_addr').text=socket.inet_ntoa(raw[::-1] if extra and sys.byteorder=='little' else raw)
    print('TCP local bind only, compensate duplicate byte conversion:',extra)
    m.find('qgc_addr').text='127.0.0.1'
    m.find('serialDevice').text='/dev/null'
    if m.findtext('use_tcp')!='true' or m.findtext('mavlink_tcp_port')!='4560':raise RuntimeError('unexpected simulator link')
    for port,kind in [(4560,socket.SOCK_STREAM),(14580,socket.SOCK_DGRAM),(14540,socket.SOCK_DGRAM)]:
        with socket.socket(socket.AF_INET,kind) as check:check.bind(('0.0.0.0',port))
    w.append(craft);tree.write('sunray.world',encoding='utf-8',xml_declaration=True)
def listen():
    import rospy
    from gazebo_msgs.msg import ModelStates
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs.point_cloud2 import read_points
    from rosgraph_msgs.msg import Clock
    rospy.init_node('sunray_passive_test')
    clocks=[];xyz=[];counts=[];subscriptions={}
    def state(m):
        if 'uav1' in m.name:
            p=m.pose[m.name.index('uav1')].position
            xyz.append([p.x,p.y,p.z])
    def scan(m):
        if len(counts)>=20:return
        n=sum(1 for x,y,z in read_points(m,field_names=('x','y','z'),skip_nans=True) if .16<x*x+y*y+z*z<1600)
        if n>0:counts.append(n)
    models=rospy.Subscriber('/gazebo/model_states',ModelStates,state,queue_size=1)
    clock=rospy.Subscriber('/clock',Clock,lambda m:clocks.append(m.clock.to_sec()),queue_size=2)
    start=time.monotonic()
    while time.monotonic()-start<65:
        for name,typ in rospy.get_published_topics():
            if typ=='sensor_msgs/PointCloud2' and ('livox' in name or 'mid360' in name) and name not in subscriptions:
                subscriptions[name]=rospy.Subscriber(name,PointCloud2,scan,queue_size=1)
        if xyz and len(counts)>=12 and clocks and clocks[-1]-clocks[0]>10:break
        time.sleep(.4)
    result=dict(lidar_topics=list(subscriptions),nonempty_counts=counts,poses=len(xyz),last_xyz=xyz[-1:] or [],sim_delta=(clocks[-1]-clocks[0]) if clocks else 0)
    print(result)
    Path('gazebo.json').write_text(json.dumps(result,indent=2))
    if not (xyz and len(counts)>=12 and result['sim_delta']>=5 and all(math.isfinite(v) for v in xyz[-1])):sys.exit(1)
if __name__=='__main__':world() if sys.argv[1]=='world' else listen()
