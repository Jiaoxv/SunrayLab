import sys,os,socket,struct,time,threading,subprocess
from scene import *
from gas import plume,source,inverse,evaluate
from bridge import records,supported
from planner import Policy,review_points
import csv
def make_world(s,extra):
    s.export(Path('.'))
    tree=ET.parse('sunray_pipe.world');w=tree.find('world')
    for item in w.findall('include'):w.remove(item)
    w.append(ET.parse('models/pipe_line/model.sdf').find('model'))
    if extra:w.append(ET.fromstring(world.OBSTACLE_TMPL.format(name='surprise',pose='12 12 0.75 0 0 0',radius='.15',height='1.5')))
    w.append(ET.fromstring("""<model name="base"><static>true</static><link name="floor">
    <collision name="floor"><geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry></collision>
    </link></model>"""))
    w.append(ET.fromstring("""<model name="patrol"><pose>0.5 0 1 0 0 0</pose><link name="body">
    <inertial><mass>1.0</mass><inertia><ixx>.004</ixx><iyy>.004</iyy><izz>.004</izz></inertia></inertial>
    <collision name="shell"><geometry><sphere><radius>.1</radius></sphere></geometry></collision>
    </link><plugin name="rays" filename="libscan.so"/></model>"""))
    tree.write('scanned.world',encoding='utf-8',xml_declaration=True)
def exact(sock,n):
    b=bytearray(n);view=memoryview(b)
    while view:
        read=sock.recv_into(view)
        if not read:raise EOFError('physics disconnected')
        view=view[read:]
    return b
def run(s,extra,sock):
    sys.path.append('/usr/lib/python3/dist-packages')
    import rospy
    from std_msgs.msg import Int32, Header
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs.point_cloud2 import create_cloud_xyz32
    rospy.init_node('sim_probe')
    ready=threading.Event()
    sub=rospy.Subscriber('/pipe_detector2/count',Int32,lambda m:ready.set())
    pub=rospy.Publisher('/lab/scans',PointCloud2,queue_size=1)
    limit=time.monotonic()+12
    while not pub.get_num_connections() or not sub.get_num_connections():
        if time.monotonic()>limit:raise RuntimeError('ROS input/output not connected')
        time.sleep(.1)
    c=s.c;policy=Policy(s.p);g=0;beta=np.exp(-.1/c['tau'])
    truth=source(s,c['source_arcs']);q=c['strength']
    rng=np.random.default_rng(c['seed'])
    stream=[];points=[];rays=[];decisions=[];initial=None;inspection=None;end=0
    def fit():
        data=np.asarray(stream)
        ids=supported(s,records('tracks.csv'))
        if not ids:raise RuntimeError('No ROS cylinder support')
        hypothesis=inverse(s,data[:,0],data[:,4:7],data[:,7],ids)
        return hypothesis,ids
    with open('measurements.csv','w',newline='') as f:
        writer=csv.writer(f);writer.writerow('time,x,y,z,probe_x,probe_y,probe_z,value,speed_x,speed_y,phase,scan_hits'.split(','))
        for frame in range(900):
            t,x,y,z,vx,vy,vz,n,m=struct.unpack('=9d',exact(sock,72))
            def cloud(count):
                if count>50000:raise ValueError('scan size')
                return np.frombuffer(exact(sock,4*int(count)),np.float32).reshape(-1,3)
            hits=cloud(n); down=cloud(m)
            p=np.array([x,y,z])
            if not np.isfinite(p).all() or z<.5 or z>1.6:raise ValueError('altitude')
            if len(down):
                # Use returns above the ground; no access to pipe axes or Gazebo entity names.
                keep=down[(down[:,2]>.010)&(down[:,2]<.14)].copy()
                if len(keep):
                    keep+=rng.normal(0,.00065,keep.shape)
                else:keep=down[:1].copy()
                stamp=rospy.Time.from_sec(1+t)
                ready.clear()
                pub.publish(create_cloud_xyz32(Header(stamp=stamp,frame_id='map'),keep.tolist()))
                if not ready.wait(9):raise RuntimeError('no PCL acknowledgement')
                points.append(keep);rays.append([t,len(down),len(keep)])
            probe=p+c['gas_offset_body_m']
            g=beta*g+(1-beta)*float((plume(probe[None,:],truth,c)@q)[0])
            val=max(0,c['background']+g+rng.normal(0,c['sigma']))
            row=[t,x,y,z,*probe,val,vx,vy,int(initial is not None),len(hits)]
            stream.append(row);writer.writerow(row);f.flush()
            if frame%40==0:print('STEP',frame,'xy',np.round(p[:2],2),'posts',len(policy.obstacles),'target',policy.idx,'gas',round(val,4),flush=True)
            vel=policy.step(t,p[:2],hits)
            if policy.idx==len(policy.goals) and initial is None:
                end=len(stream);initial,ids=fit();goals=review_points(s,initial,policy.obstacles)
                print('FIT',initial['arcs_m'],'support',ids,'review',goals,flush=True)
                if not goals:raise RuntimeError('no review points')
                policy.goals.extend(goals)
                dump('first_fit.json',dict(fit=initial,segments=ids,reviews=goals))
            done=initial is not None and policy.idx==len(policy.goals)
            decisions.append([t,*vel,policy.idx,policy.plans])
            sock.sendall(struct.pack('=4d',*vel,1.,float(done)))
            if done:break
        else:raise RuntimeError('time limit')
    np.savez_compressed('scan_samples.npz',**{'cloud_%04d'%i:v for i,v in enumerate(points)})
    table('rays.csv','t,down_hits,roi_points',rays)
    table('commands.csv','t,desired_vx,desired_vy,goal_index,plans',decisions)
    dump('events.json',policy.events)
    final,ids=fit()
    trace=np.loadtxt('physics.csv',skiprows=1,delimiter=',')
    t=trace[:,0];x=trace[:,1:4]; mask=t<=stream[end-1][0]+1e-6
    audit=s.audit(t[mask],x[mask]); all_obs=s.obs
    distances=[clearance(x[:,:2],o[None,:],.1) for o in s.obs]
    if extra:
        all_obs=np.vstack([s.obs,[3.3,1.5,.15]])
        distances.append(clearance(x[t>=9,:2],all_obs[-1:],.1))
    changes=[e for e in policy.events if e[1]=='plan' and e[-1]==4 and e[0]>=9]
    audit['min_clearance_m']=min(distances)
    audit['geometry_ok']=bool(audit['data_ok'] and min(distances)>0)
    checks={'patrol':audit['geometry_ok'],'post_count':len(policy.obstacles)==len(all_obs),
          'new_plan':not extra or bool(changes),'PCL_segments':len(ids)==len(s.l),
          'review_done':policy.idx==len(policy.goals)>len(s.p),
          'matched_both':evaluate(s,final,c['source_arcs'])['tp']==len(c['source_arcs']),
          'no_false':evaluate(s,final,c['source_arcs'])['fp']==0}
    summary=dict(audit=audit,duration=t[-1],obstacles=all_obs,clearance=distances,scans=len(points),segments=ids,plans=policy.plans,
          n_reviews=len(goals),waypoints=policy.goals,first=evaluate(s,initial,c['source_arcs']),after=evaluate(s,final,c['source_arcs']),
          estimates=final['arcs_m'],checks=checks)
    dump('summary.json',summary);dump('final_fit.json',final)
    print('RESULT',summary,flush=True)
    if not all(checks.values()):raise RuntimeError('check summary.json')
if __name__=='__main__':
    extra='EXTRA_COLUMN' in os.environ
    s=Scene(read(ROOT/'config/scene.json'));make_world(s,extra)
    with socket.socket(socket.AF_UNIX) as listen:
        listen.bind('sim.sock');listen.listen(1);listen.settimeout(35)
        with open('server.log','w') as logs:
            server=subprocess.Popen(['gzserver','--verbose','scanned.world'],stdout=logs,stderr=subprocess.STDOUT)
            try:
                conn,_=listen.accept()
                with conn:conn.settimeout(40);run(s,extra,conn)
            finally:
                server.terminate()
                try:server.wait(8)
                except subprocess.TimeoutExpired:server.kill();server.wait()
