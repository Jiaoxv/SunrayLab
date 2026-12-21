"""Run only with offline.launch on an isolated ROS master."""
import rospy
from pathlib import Path
from std_msgs.msg import Header, Int32
from sensor_msgs.msg import PointCloud2
from sensor_msgs.point_cloud2 import create_cloud_xyz32
import time
rospy.init_node("fixture_publisher")
base=Path(__file__).resolve().parent
with (base/"demo/synthetic_pipe_room.pcd").open() as f:
    for line in f:
        if line.strip()=="DATA ascii":break
    points=[list(map(float,line.split())) for line in f if line.strip()]
assert len(points)==39466
pub=rospy.Publisher("/patrol_test/fixture",PointCloud2,queue_size=1)
limit=time.monotonic()+10
while not pub.get_num_connections():
    if time.monotonic()>limit:raise RuntimeError("offline.launch not connected")
    time.sleep(.1)
counts=[]
sub=rospy.Subscriber("/patrol_test/count",Int32,lambda m:counts.append(m.data))
time.sleep(.5)
for i in range(8):
    msg=create_cloud_xyz32(Header(stamp=rospy.Time.from_sec(1+i*.3),frame_id="fixture"),points)
    pub.publish(msg)
    expiry=time.monotonic()+15
    while len(counts)<=i and time.monotonic()<expiry: time.sleep(.05)
    if len(counts)<=i:raise SystemExit('ROS detector timeout')
print("counts:",counts)
if counts != [0]+[1]*7:
    raise SystemExit("FAIL: inspect timing, plane removal and cylinder fit")
print("PASS: ROS smoke test only")
