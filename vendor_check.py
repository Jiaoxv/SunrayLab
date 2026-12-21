"""Audits only the simulator, does not talk to hardware or send flight commands."""
import sys,hashlib,tarfile,re,json
from pathlib import Path
from xml.etree import ElementTree as et
base=Path(__file__).resolve().parent
z=tarfile.open(sys.argv[1] if len(sys.argv)>1 else base/'inspect/configs.tgz')
def entry(s):
    p=next(p for p in z.getnames() if p.endswith('/'+s))
    b=z.extractfile(p).read()
    return dict(path=p[2:],sha256=hashlib.sha256(b).hexdigest()),b
names=['launch_uav_demo/sunray_sim_with_3dlidar.launch','launch_basic/sunray_px4_basic.launch','launch_basic/sunray_mavros_sim.launch','sunray150_with_mid360/sunray150_with_mid360.sdf.jinja','sunray150_with_mid360/sunray150_with_mid360.sdf','livox_mid360/livox_mid360.sdf','sunray_planner_utils/launch/sunray_ego_single_mid360.launch','sunray_planner_utils/launch/point_cloud_transform.launch','livox_laser_simulation/CMakeLists.txt']
raw=[entry(n) for n in names]
doc=lambda i:et.fromstring(raw[i][1])
a=doc(0).find("./arg[@name='vehicle']").attrib['default']
l=doc(5).find('.//sensor[@name="laser_livox"]/plugin')
def arg(i,name):return doc(i).find("./arg[@name='%s']"%name).get("default")
assert a=='sunray150_with_mid360' and b'model://livox_mid360' in raw[3][1]
assert l.findtext('publish_pointcloud_type')=='1'
report=dict(vehicle=a,laser_plugin=l.get('filename'),scan_pattern=l.findtext('csv_file_name'),lidar_topic=l.findtext('ros_topic'),spawn_xy=[arg(0,'uav_init_x'),arg(0,'uav_init_y')],ego_odom=arg(6,'odom_topic'),ego_cloud=arg(6,'global_pointcloud_topic'),configuration_files=[i[0] for i in raw])
print(json.dumps(report,ensure_ascii=False,indent=2))
(base/'model_manifest.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
