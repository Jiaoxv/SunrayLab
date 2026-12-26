"""Isolated Gazebo virtual instrument. Only its scalar reading is public."""
import sys,os
sys.path.append('/usr/lib/python3/dist-packages')
import rospy
from gazebo_msgs.msg import ModelStates
from std_msgs.msg import Float32
from volume_flow import fixture,sample,Path,np

if os.environ.get('ROS_MASTER_URI')!='http://127.0.0.1:11806':raise RuntimeError('SITL only')
rospy.init_node('virtual_tracer')
if not rospy.get_param('/use_sim_time'):raise RuntimeError('simulation clock required')
d=Path(os.environ['RUN_LOG'])
wind=(float(os.getenv('TRACER_CROSSWIND','0')),float(os.getenv('TRACER_WIND_Y','1')))
multi=os.getenv("MULTI_TRIAL")
if multi:
    spec=os.getenv('TRACER_SOURCES')
    if spec is None:
        g=fixture(d,wind=wind)
        second=fixture(d,'rise1_1',.49,g['wind'])
        g['sources']=np.vstack([g['source'],second['source']])
        g['c']+=second['c']
        g['mass_error']=max(g['mass_error'],second['mass_error'])
    else:
        from volume_scenario import build
        g=build(d,spec,wind)
    from geometry_msgs.msg import Vector3
    breeze=rospy.Publisher('/lab/anemometer',Vector3,queue_size=1)
    noise=np.random.default_rng(947)
else:
    g=fixture(d,wind=wind)
np.savez_compressed(d/'volume.npz',**g)
out=rospy.Publisher('/lab/tracer',Float32,queue_size=1)
rng=np.random.default_rng(710)
last=0.;value=0.
def ingest(m):
    global last,value
    t=rospy.get_time()
    if t-last<.09 or 'uav1' not in m.name:return
    p=m.pose[m.name.index('uav1')].position
    if multi:breeze.publish(Vector3(*(g['wind']+noise.normal(0,.12,2)),0.))
    raw=sample(g,[p.x,p.y,p.z])[0]
    value+=(-np.expm1(-(t-last)/.42))*(raw-value)
    last=t
    out.publish(Float32(data=max(0.,value+rng.normal(0,.001))))
s=rospy.Subscriber('/gazebo/model_states',ModelStates,ingest,queue_size=1)
rospy.spin()
