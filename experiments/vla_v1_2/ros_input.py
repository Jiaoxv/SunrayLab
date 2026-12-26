"""Passive Noetic input, no publishers or service calls. Simulated local frame only."""
from pathlib import Path
import os, csv, time, queue
import numpy as np

def image(msg,depth):
    expected=('32FC1',) if depth else ('rgb8','bgr8')
    if msg.encoding not in expected or (msg.height,msg.width)!=(240,320):
        raise ValueError('unsupported camera encoding or shape')
    n=4 if depth else 3
    if msg.step<320*n or len(msg.data)!=240*msg.step:raise ValueError('stride')
    packed=np.frombuffer(msg.data,np.uint8).reshape(240,msg.step)[:,:320*n].copy()
    if depth:
        d=packed.view('>f4' if msg.is_bigendian else '<f4')[::2,::2].astype('f')
        d[~np.isfinite(d)]=0
        return d
    rgb=packed.reshape(240,320,3)[::2,::2]
    return rgb[:,:,::-1] if msg.encoding=='bgr8' else rgb

def listen(obs,flight,tick,stop):
    import rospy
    from sensor_msgs.msg import Image
    from geometry_msgs.msg import PoseStamped,TwistStamped
    master=os.environ.get('ROS_MASTER_URI')
    if master not in ['http://127.0.0.1:11806','http://127.0.0.1:11986'] or os.getenv('ROS_IP')!='127.0.0.1':
        raise RuntimeError('local simulation only')
    if master.endswith('11986'):obs.source='ROS 隔离测试 · 历史传感器重放'
    rospy.init_node('vla_passive',anonymous=True,disable_signals=True)
    if not rospy.get_param('/use_sim_time',False):raise RuntimeError('sim clock required')
    events=queue.Queue(maxsize=128);lost=queue.SimpleQueue()
    def receive(m,k):
        try:events.put_nowait((k,m,rospy.get_time()))
        except queue.Full:lost.put(1)
    subs=[rospy.Subscriber(topic,typ,receive,callback_args=k,queue_size=8,buff_size=4000000) for k,topic,typ in [
        ('rgb','/facade/image_raw',Image),('depth','/facade/depth',Image),
        ('v','/mavros/local_position/velocity_local',TwistStamped),('pose','/district/pose',PoseStamped)]]
    latest={};last_depth=-1;seen={};lastseq={}
    def labels():
        if not flight.exists():return []
        with flight.open() as f:lines=f.readlines()
        if lines and not lines[-1].endswith('\n'):lines.pop()
        return [(float(r['t']),r['label']) for r in csv.DictReader(lines)]
    commands=[];refresh=0
    try:
        while not stop.is_set() and not rospy.is_shutdown():
            try:k,m,now=events.get(timeout=.2)
            except queue.Empty:continue
            while not lost.empty():lost.get();obs.skips['queue_overflow']+=1
            t=m.header.stamp.to_sec()
            if k in lastseq and m.header.seq>lastseq[k]+1:obs.skips[k+'_seq_missing']+=m.header.seq-lastseq[k]-1
            lastseq[k]=m.header.seq
            if not np.isfinite(t) or t<=0 or t>now+.000001 or now-t>.25:
                obs.skips['invalid_stamp']+=1;continue
            if t<=seen.get(k,-1):obs.skips['out_of_order']+=1;continue
            seen[k]=t
            if k!='pose':latest[k]=(t,m);continue
            if m.header.frame_id!='map':obs.skips['wrong_frame']+=1;continue
            if time.monotonic()>=refresh:commands=labels();refresh=time.monotonic()+.05
            ct,label=next(((a,c) for a,c in reversed(commands) if a<=t),(-1,''))
            p=m.pose.position;q=m.pose.orientation
            if not np.isfinite([p.x,p.y,p.z]).all():obs.reject('bad_position');continue
            obs.position(dict(t=t,x=p.x,y=p.y,z=p.z,label=label if t-ct<=.35 else ''))
            if len(latest)!=3:obs.reject('waiting_inputs');tick();continue
            td,depth=latest['depth'];tr,rgb=latest['rgb'];tv,v=latest['v']
            if td<=last_depth:tick();continue
            if max(td,tr,tv)>t:obs.reject('ahead_of_pose');tick();continue
            if max(t-td,t-tr)>.12 or t-tv>.18 or abs(tr-td)>.055:
                obs.reject('sensor_skew');tick();continue
            if depth.header.frame_id!=rgb.header.frame_id or not depth.header.frame_id or v.header.frame_id not in ('map','map_relative'):
                obs.reject('wrong_frame');tick();continue
            last_depth=td
            speed=v.twist.linear
            try:
                obs.frame(dict(t=t,td=td,rgb=image(rgb,False),depth=image(depth,True),
                    velocity=np.array([speed.x,speed.y,speed.z]),rotation=np.array([q.x,q.y,q.z,q.w])))
                if obs.latest is not None:obs.latest.update(command_t=ct,rgb_t=tr,velocity_t=tv,received_t=now)
            except ValueError:obs.reject('camera_format')
            tick()
    finally:
        for s in subs:s.unregister()

