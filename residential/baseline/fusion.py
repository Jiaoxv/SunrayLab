"""SITL facade localization. No model state, simulator pose or reference file inputs."""
import sys,os,json,csv
sys.path.append('/usr/lib/python3/dist-packages')
import numpy as np,rospy
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image,PointCloud2,Imu
from sensor_msgs.point_cloud2 import read_points
from geometry_msgs.msg import PoseStamped,TwistStamped
from std_msgs.msg import Float32
assert os.environ['ROS_MASTER_URI']=='http://127.0.0.1:11806'
rospy.init_node('wall_localization')
assert rospy.get_param('/use_sim_time')
home=np.array([-3.2,-6.3,.041])
p=home.copy()
stations=np.array(json.load(open('layout.json'))['stations'])
streams={};seen={};updates=[0,0];R=Rotation.identity()
pub=rospy.Publisher('/mavros/vision_pose/pose',PoseStamped,queue_size=1)
out=rospy.Publisher('/district/pose',PoseStamped,queue_size=1)
near=rospy.Publisher('/district/forward',Float32,queue_size=1)
log=csv.writer(open('fusion.csv','w',buffering=1))
log.writerow('t,x,y,z,lidar,depth,lx,ly,lz,dx,dy,depth_range'.split(','))
def sub(key,topic,typ):
    return rospy.Subscriber(topic,typ,lambda m:streams.update({key:(rospy.get_time(),m)}),queue_size=1,buff_size=4000000)
subs=[sub('L','/uav1/livox/lidar',PointCloud2),sub('D','/facade/depth',Image),
      sub('I','/mavros/imu/data',Imu),sub('V','/mavros/local_position/velocity_local',TwistStamped)]
rate=rospy.Rate(35)
prev=0;lastsave=-10;last_sensor=0;recent={};dist=0
v,u=np.mgrid[:240:2,:320:2]
rays=np.stack([np.ones(u.shape),(159.5-u)/160,(119.5-v)/160],axis=-1)
def median(x,minimum):
    if len(x)<minimum:return np.nan
    m=np.median(x)
    return np.median(x[np.abs(x-m)<.06])
def risers(a):
    x,y,z=a.T+p[:,None]
    # Exclude horizontal header, taps and ground. Use only vertical runs.
    mask=(abs(x+.68)<.135)&(z>.22)&(abs(z-2.5)>.17)
    vals=y[mask];height=z[mask]
    if len(vals)<4:return np.nan
    grid=np.r_[-7.4,stations,7.4]
    errors=grid[None,:]-vals[:,None]
    match=errors[np.arange(len(vals)),abs(errors).argmin(1)]
    good=(abs(match)<.34)&(((height>2.62)&(height<8.55))|((abs(vals)>7.0)&(height<2.35)))
    if good.sum()<4:return np.nan
    return p[1]+np.median(match[good])
def obs(a):
    wall=a[(abs(a[:,0]+p[0])<.24)&(a[:,2]+p[2]>.18)]
    return -median(wall[:,0],18),risers(a)
while not rospy.is_shutdown():
    rate.sleep();t=rospy.get_time()
    if not all(k in streams for k in 'ILD'):continue
    dt=min(.08,max(0,t-prev));prev=t
    if 'V' in streams and t-streams['V'][0]<.2:
        vel=streams['V'][1].twist.linear
        p+=np.clip([vel.x,vel.y,vel.z],-.85,.85)*dt
    q=streams['I'][1].orientation
    if np.linalg.norm([q.x,q.y,q.z,q.w])<.9:continue
    R=Rotation.from_quat([q.x,q.y,q.z,q.w])
    measurements=[]
    for idx,key in enumerate('LD'):
        stamp,m=streams[key]
        if t-stamp>.24 or seen.get(key)==m.header.seq:continue
        seen[key]=m.header.seq
        if key=='L':
            raw=np.array(list(read_points(m,field_names=('x','y','z'),skip_nans=True))).reshape(-1,3)
            raw=raw[(np.linalg.norm(raw,axis=1)>.4)&(np.linalg.norm(raw,axis=1)<13)]
            x,y,z=raw.T
            a=R.apply(np.c_[(x+z)/np.sqrt(2),y,(z-x)/np.sqrt(2)]+[.036,-.0155,.175])
            floor=a[(abs(a[:,2]+p[2])<.32)&(np.linalg.norm(a[:,:2],axis=1)<7)]
            h=-median(floor[:,2],45)
            if len(floor)>80:
                hfit=np.linalg.lstsq(np.c_[floor[:,:2],np.ones(len(floor))],floor[:,2],rcond=None)[0]
                if abs(hfit[2]+h)<.09:h=-hfit[2]
            scan=a
        else:
            depth=np.frombuffer(m.data,'<f4').reshape(m.height,m.width)[::2,::2]
            ok=(depth>.2)&(depth<11)
            a=R.apply(rays[ok]*depth[ok,None]+[.13,0,.06])
            h=np.nan
            center=depth[48:72,60:100]
            if np.isfinite(center).any():
                dist=np.nanpercentile(center,2);near.publish(float(dist))
        if len(a)<50:continue
        xx,yy=obs(a)
        vec=np.array([xx,yy,h])
        if not np.isfinite(vec).any():continue
        recent[key]=t;updates[idx]+=1
        measurements.append((key,vec))
    if measurements:
        num=np.zeros(3);den=np.zeros(3)
        for key,vec in measurements:
            weight=np.array([.48,.36,.63] if key=='L' else [.35,.58,0])*np.isfinite(vec)
            num+=weight*np.nan_to_num(vec-p);den+=weight
        p+=np.clip(num/np.maximum(den,1),-.075,.075)
        values=dict(measurements)
        log.writerow([t,*p,*updates,*values.get('L',[np.nan]*3),*values.get('D',[np.nan]*3)[:2],dist])
        if t-lastsave>1.5 and all(k in recent for k in 'LD'):
            print(round(t,2),p.round(3),updates,flush=True)
            np.savez_compressed('frame_%05d.npz'%round(t*100),depth=depth,scan=scan,estimate=p)
            lastsave=t
    if any(t-recent.get(k,-99)>.45 for k in 'LD') or t-streams['I'][0]>.3:continue
    msg=PoseStamped();msg.header.frame_id='map';msg.header.stamp=rospy.Time.now()
    msg.pose.orientation=q
    msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=p
    out.publish(msg)
    msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=p-home
    pub.publish(msg)


