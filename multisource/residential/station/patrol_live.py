"""ROS capture and local SLAM, limited to the isolated simulation master."""
import os,sys,csv,queue,threading
from pathlib import Path
sys.path.append('/usr/lib/python3/dist-packages')
import numpy as np,rospy
from sensor_msgs.msg import Image,PointCloud2,Imu
from sensor_msgs.point_cloud2 import read_points,create_cloud_xyz32
from std_msgs.msg import Header,Float32
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped,TwistStamped
from slam import Mapper,laser

if os.environ.get('ROS_MASTER_URI')!='http://127.0.0.1:11806':raise RuntimeError('SITL only')
rospy.init_node('facade_slam')
if not rospy.get_param('/use_sim_time'):raise RuntimeError('sim clock required')
folder=Path(os.environ['RUN_LOG'])
def pub(topic,typ):return rospy.Publisher(topic,typ,queue_size=1)
ev=pub('/mavros/vision_pose/pose',PoseStamped)
loc=pub('/district/pose',PoseStamped)
world=pub('/lab/world',PointCloud2)
tubes=pub('/lab/scans',PointCloud2)
odom=pub('/lab/odom',Odometry)
near=pub('/district/forward',Float32)
streams={}
def sub(key,topic,typ):
    return rospy.Subscriber(topic,typ,lambda m:streams.update({key:(rospy.get_time(),m)}),queue_size=1,buff_size=4000000)
subs=[sub('L','/uav1/livox/lidar',PointCloud2),sub('D','/facade/depth',Image),
      sub('I','/mavros/imu/data',Imu),sub('V','/mavros/local_position/velocity_local',TwistStamped),
      sub('C','/facade/image_raw',Image)]
from patrol_slam import LoopMapper
mapper=LoopMapper()
poor_since=None
from wall_yaw import estimate
from slam import pixels,EXTRINSIC,Rotation
heading_bias=0.
from upright_lock import Uprights
anchors=Uprights() if os.getenv('BLIND_SEARCH') else None
clearance=pub('/district/nearby',PointCloud2)
latest=None
def publish(_):
    item=latest
    if item is None or rospy.get_time()-item[0]>.32:return
    t,p,quat,twist=item
    m=PoseStamped(header=Header(frame_id='map',stamp=rospy.Time.now()))
    m.pose.position.x,m.pose.position.y,m.pose.position.z=p
    q=m.pose.orientation;q.x,q.y,q.z,q.w=quat
    loc.publish(m)
    o=Odometry(header=Header(frame_id='world',stamp=m.header.stamp))
    o.pose.pose=m.pose
    if twist is not None:o.twist.twist=twist
    odom.publish(o)
    m.pose.position.x,m.pose.position.y,m.pose.position.z=p-mapper.base
    ev.publish(m)
timer=rospy.Timer(rospy.Duration(.033),publish)
frames=queue.Queue(maxsize=30)
def record():
    while True:
        row=frames.get()
        if row is None:break
        f=folder/('frame_%08d.npz'%round(row['t']*1000))
        with f.with_suffix('.tmp').open('wb') as fd:np.savez_compressed(fd,**row)
        f.with_suffix('.tmp').replace(f)
threading.Thread(target=record,daemon=True).start()
log=csv.writer(open('fusion.csv','w',buffering=1))
log.writerow('t,x,y,z,vx,vy,vz,matches,revisit,wall,age_floor,age_wall,delay,depth_dt,snaps'.split(','))
rate=rospy.Rate(48)
last=lastsave=lastworld=lastpipe=-100
anchor=None
while not rospy.is_shutdown():
    try:rate.sleep()
    except rospy.ROSInterruptException:break
    s=streams.copy();now=rospy.get_time()
    if any(k not in s or now-s[k][0]>.19 for k in 'LDI'):continue
    t,m=s['L']
    if t<=last:continue
    last=t
    td,d=s['D']
    if abs(t-td)>.12:continue
    q=s['I'][1].orientation;imu=np.array([q.x,q.y,q.z,q.w])
    if np.linalg.norm(imu)<.9:continue
    twist=s['V'][1].twist if 'V' in s and now-s['V'][0]<.18 else None
    v=twist.linear if twist is not None else None
    speed=np.array([v.x,v.y,v.z]) if v else np.zeros(3)
    depth=np.frombuffer(d.data,'<f4').reshape(d.height,d.width)[::2,::2]
    raw=np.array(list(read_points(m,field_names=('x','y','z'),skip_nans=True))).reshape(-1,3)
    r2=(raw*raw).sum(1);scan=laser(raw[(r2>.16)&(r2<169)])
    if len(scan)<200:continue
    measured=imu
    if anchors:
        if 'C' in s and abs(s['C'][0]-td)<.055 and mapper.p[2]>1.55:
            c=s['C'][1]
            if c.encoding.lower() in ('rgb8','bgr8'):
                rgb=np.frombuffer(c.data,np.uint8).reshape(c.height,c.width,3)[::2,::2]
                if c.encoding.lower()=='bgr8':rgb=rgb[:,:,::-1]
                r,g,b=rgb.astype(float).transpose(2,0,1)
                ok=(r>60)&(r>1.42*g)&(g>2*b)&(g>18)&(depth>.25)&(depth<8)
                if ok.sum()>=45:
                    optical=pixels(*depth.shape)[ok]*depth[ok,None]+EXTRINSIC
                    heading_bias=estimate(Rotation.from_quat(imu).apply(optical),heading_bias)
        imu=(Rotation.from_euler('z',heading_bias)*Rotation.from_quat(imu)).as_quat()
    out=mapper.step(t,scan,depth,imu,speed,td-t)
    if out is None:continue
    p,R,rays,cloud,valid=out
    if anchors and 'C' in s and abs(s['C'][0]-td)<.07 and p[2]>1.8:
        c=s['C'][1]
        if c.encoding.lower() in ('rgb8','bgr8'):
            rgb=np.frombuffer(c.data,np.uint8).reshape(c.height,c.width,3)[::2,::2]
            if c.encoding.lower()=='bgr8':rgb=rgb[:,:,::-1]
            r,g,b=rgb[valid].astype(float).T
            q=cloud[(r>60)&(r>1.42*g)&(g>2*b)&(g>18)]
            corr=anchors.update(t,p,R,q)
            p+=corr
            mapper.p+=corr
    if not np.isfinite(p).all():raise RuntimeError('invalid pose')
    if anchors and p[2]>.8 and mapper.conf<80:
        if poor_since is None:poor_since=t
        if t-poor_since>.3:continue
    else:poor_since=None
    if t-mapper.last_floor>.42:continue
    latest=(t,p,R.as_quat(),twist)
    nearby=np.vstack((rays,cloud[::3]))
    nearby=nearby[(np.linalg.norm(nearby[:,:2],axis=1)<(6.5 if os.getenv("CLOUD_NAV") else 2.4))&(abs(nearby[:,2])<.8)]
    clearance.publish(create_cloud_xyz32(Header(frame_id='map_relative',stamp=rospy.Time.now()),nearby.tolist()))
    center=depth[48:72,60:100];center=center[np.isfinite(center)&(center>.2)]
    near.publish(float(np.percentile(center,2)) if len(center) else 10.)
    log.writerow([t,*p,*speed,mapper.conf,mapper.loop_count,mapper.wall,t-mapper.last_floor,t-mapper.latest_wall,rospy.get_time()-t,td-t,mapper.snap_count])
    if t-lastworld>.13:
        xyz=np.vstack((rays,cloud[::8]))+p
        xyz=xyz[(xyz[:,2]>.23)&(xyz[:,2]<10)]
        world.publish(create_cloud_xyz32(Header(frame_id='world',stamp=rospy.Time.now()),xyz.tolist()))
        lastworld=t
    if t-lastpipe>.32 and p[2]>1.15:
        a=np.vstack((rays,cloud))+p
        dx=mapper.wall-R.inv().apply(a-p)[:,0]
        roi=a[(dx>.25)&(dx<1.25)&(a[:,2]>.2)]
        if len(roi)>40:tubes.publish(create_cloud_xyz32(Header(frame_id='map',stamp=rospy.Time.now()),roi.tolist()))
        lastpipe=t
    if t-lastsave>1.25 or (t-lastsave>.26 and np.linalg.norm(anchor-p)>.135):
        rgb=np.empty((0,3),np.uint8)
        if 'C' in s and abs(s['C'][0]-td)<.12:
            c=s['C'][1]
            if c.encoding.lower() in ('rgb8','bgr8'):
                rgb=np.frombuffer(c.data,np.uint8).reshape(c.height,c.width,3)[::2,::2]
                if c.encoding.lower()=='bgr8':rgb=rgb[:,:,::-1]
        if not frames.full():
            frames.put(dict(t=t,td=td,scan=scan.astype('f4'),depth=depth,rgb=rgb,imu=imu,raw_imu=measured,heading_bias=heading_bias,velocity=speed,
                p=p,rotation=R.as_quat(),wall=mapper.wall,matches=mapper.conf,revisit=mapper.loop_count))
            print(round(t,2),p.round(3),mapper.conf,len(rgb),round(mapper.wall,3),flush=True)
            anchor=p;lastsave=t
