"""Publish recorded observations only on a private temporary test master. Never target a flight master."""
import os, subprocess, time, threading, socket, tempfile, signal
from observer import *
from ros_input import listen
def run():
    import rospy,rosgraph
    from geometry_msgs.msg import PoseStamped,TwistStamped
    from sensor_msgs.msg import Image
    from rosgraph_msgs.msg import Clock
    for _ in range(100):
        if rosgraph.is_master_online():break
        time.sleep(.05)
    assert rosgraph.is_master_online()
    rospy.set_param('/use_sim_time',True)
    folder=ST/'results/fleet-k6lOa7AI'
    obs=Observer('test');stop=threading.Event()
    thread=threading.Thread(target=listen,args=(obs,folder/'flight.csv',lambda:None,stop),daemon=True)
    thread.start()
    for _ in range(100):
        if rospy.core.is_initialized():break
        time.sleep(.05)
    topics=['/clock','/facade/image_raw','/facade/depth','/mavros/local_position/velocity_local','/district/pose']
    writers=[rospy.Publisher(k,typ,queue_size=5) for k,typ in zip(topics,[Clock,Image,Image,TwistStamped,PoseStamped])]
    try:
        for _ in range(100):
            if all(w.get_num_connections() for w in writers):break
            time.sleep(.05)
        assert all(w.get_num_connections() for w in writers)
        used=0
        with (folder/'flight.csv').open() as f:rows=[r for r in csv.DictReader(f) if float(r['t'])>=40]
        idx=0
        for p in sorted(folder.glob('frame_*.npz')):
            with np.load(p) as f:
                t=float(f['t']); td=float(f['td'])
                if t<40 or t>80 or td>t:continue
                rgb=f['rgb'];depth=f['depth'];pos=f['p'];q=f['rotation'];v=f['velocity']
            if rgb.shape!=(120,160,3):continue
            stamp=rospy.Time.from_sec
            # Replay the intervening measured positions instead of treating sparse keyframes as the pose stream.
            while idx<len(rows) and float(rows[idx]['t'])<=t:
                row=rows[idx];idx+=1
                a=float(row['t'])
                if a==t:continue
                writers[0].publish(Clock(stamp(a)));time.sleep(.004)
                m=PoseStamped();m.header.frame_id='map';m.header.stamp=stamp(a)
                m.pose.position.x,m.pose.position.y,m.pose.position.z=[float(row[k]) for k in 'xyz']
                m.pose.orientation.w=1
                writers[4].publish(m);time.sleep(.004)
            writers[0].publish(Clock(stamp(t)));time.sleep(.02)
            for w,pix,enc,step in [(writers[1],rgb,'rgb8',960),(writers[2],depth.astype('<f4'),'32FC1',1280)]:
                msg=Image(width=320,height=240,encoding=enc,step=step,data=pix.repeat(2,0).repeat(2,1).tobytes())
                msg.header.stamp=stamp(td);msg.header.frame_id='depth_optical';w.publish(msg)
            speed=TwistStamped();speed.header.stamp=stamp(t);speed.header.frame_id='map'
            speed.twist.linear.x,speed.twist.linear.y,speed.twist.linear.z=v;writers[3].publish(speed)
            time.sleep(.025)
            pose=PoseStamped();pose.header.frame_id='map';pose.header.stamp=stamp(t)
            pose.pose.position.x,pose.pose.position.y,pose.pose.position.z=pos
            r=pose.pose.orientation;r.x,r.y,r.z,r.w=q
            writers[4].publish(pose);time.sleep(.02);used+=1
        time.sleep(.2)
    finally:stop.set();thread.join(3)
    snap=obs.snapshot();snap.update(published=used)
    print(snap,flush=True)
    assert len(obs.scored)>4 and all(max(r['command_t'],r['velocity_t'],r['rgb_t'])<=r['t']<=r['score_t']-1+1e-8 for r in obs.scored)
    save('ros_check.json',snap);table('ros_check.csv',obs.scored)
    rospy.signal_shutdown('end')
if __name__=='__main__':
    with tempfile.TemporaryDirectory() as tmp:
        os.environ.update(ROS_IP='127.0.0.1',ROS_MASTER_URI='http://127.0.0.1:11986',ROS_HOME=tmp)
        os.environ.pop('ROS_HOSTNAME',None)
        with socket.socket() as s:s.bind(('127.0.0.1',11986))
        master=subprocess.Popen(['roscore','-p','11986'],start_new_session=True,stdout=subprocess.DEVNULL)
        try:run()
        finally:
            if master.poll() is None:os.killpg(master.pid,signal.SIGINT)
            master.wait(15)

