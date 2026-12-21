"""Offline stress tests on a recorded SITL patrol and generated pipe surfaces."""
import numpy as np,sys,csv,threading,time
sys.path.append("/usr/lib/python3/dist-packages")
from scene import Scene,read,ROOT,Path,dump,table
from gas import simulate,evaluate
from joint_fit import estimate
from bridge import records,supported

def gas_test(folder,randomize=False):
    s=Scene(read(ROOT/'config/scene.json'))
    a=np.loadtxt(folder/'flight.csv',delimiter=',')
    a=a[a[:,7]==0]
    t=a[:,0];p=a[:,1:4]+s.c['gas_offset_body_m']
    ids=read(folder/'report.json')['segments']
    results=[]
    for n in range(4):
        for seed in range(12):
            rng=np.random.default_rng(2000+seed)
            arcs=[.62,3.62,6.68][:n]
            if randomize:
                arcs=sorted(rng.uniform(.05,s.length-.05,n))
                while n>1 and min(np.diff(arcs))<.45:arcs=sorted(rng.uniform(.05,s.length-.05,n))
            wind=np.array(s.c['wind_xy'])+rng.uniform(-.045,.045,2)
            tau=rng.uniform(.2,.46)
            delay=rng.uniform(.02,.12)
            actual=SceneQuiet(s,wind,tau)
            y=simulate(actual,t,p,rng,arcs,[1.6,1.3,1.7][:n])
            mask=rng.random(len(t))>.06
            # Delayed measurement stamped on arrival, nominal 40 ms compensation.
            probe=np.stack([np.interp(t+delay-.04,t,x) for x in p.T],1)
            probe[:,:2]+=np.linspace(0,1,len(t))[:,None]*rng.normal(0,.025,2)
            fit=estimate(s,t[mask],probe[mask],y[mask],ids)
            e=evaluate(s,fit,arcs)
            results.append([n,2000+seed,*wind,tau,delay,e['tp'],e['fp'],e['fn'],sum(e['errors_m']),fit['arcs_m'],arcs])
    table('matrix.csv','sources,seed,wind_x,wind_y,tau,delay,tp,fp,fn,error_sum_m,estimates,truth',results)
    summary=[]
    for n in range(4):
        r=np.array([x[6:10] for x in results if x[0]==n])
        tp,fp,fn,err=r.sum(0)
        summary.append(dict(n=n,trials=len(r),tp=tp,fp=fp,fn=fn,fp_trial_rate=np.mean(r[:,1]>0),
                      recall=tp/(tp+fn) if n else None,miss=fn/(tp+fn) if n else None,mae=err/tp if tp else None))
    dump('metrics.json',summary);print(summary)

def SceneQuiet(s,wind,tau):
    from copy import copy
    a=copy(s);a.c=dict(s.c,wind_xy=wind,tau=tau)
    return a

def pcl_test(folder):
    import rospy
    from sensor_msgs.point_cloud2 import create_cloud_xyz32
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Header,Int32
    rospy.init_node('replay_lab')
    ready=threading.Event()
    ack=rospy.Subscriber('/pipe_detector2/count',Int32,lambda m:ready.set())
    pub=rospy.Publisher('/lab/scans',PointCloud2,queue_size=1)
    while not pub.get_num_connections() or not ack.get_num_connections():time.sleep(.1)
    t=1;res=[]
    def trial(name,clouds,seed):
        nonlocal t
        t+=5;begin=t
        for x in clouds:
            t+=.5;ready.clear()
            pub.publish(create_cloud_xyz32(Header(frame_id='map',stamp=rospy.Time.from_sec(t)),x.tolist()))
            if not ready.wait(6):raise TimeoutError(name)
        rows=[r for r in records('tracks.csv') if int(r['t_ns'])>begin*1e9 and r['observed']=='1']
        axes=[np.arctan2(float(r['uy']),float(r['ux']))%np.pi for r in rows]
        res.append([name,seed,len(clouds),len(set(r['t_ns'] for r in rows)),len(rows),sum(abs(np.cos(v))>.9 for v in axes),sum(abs(np.sin(v))>.9 for v in axes),supported(s,rows) if name.startswith('flight') else []])
    s=Scene(read(ROOT/'config/scene.json'))
    archive=np.load(folder/'clouds.npz')
    raw=[archive[k] for k in archive.files]
    trial('flight',raw,0)
    for seed in range(3):
        rng=np.random.default_rng(seed)
        trial('flight_drop_noise_drift',[x+rng.normal(0,.0015,x.shape)+[.04*i/len(raw),0,0] for i,x in enumerate(raw) if rng.random()>.3],seed)
        trial('flight_occluded',[x[(x[:,0]<1.7)|(x[:,0]>2.3)] for x in raw],seed)
        for kind in ['straight','curve','branch']:
            clouds=[]
            for i in range(10):
                u=rng.uniform(-.7,.7,1200);v=rng.uniform(-1.38,1.38,len(u))
                cloud=np.c_[u+1,.033*np.sin(v),.033*(1+np.cos(v))]
                if kind=='curve':
                    cloud[:,0]=1+(2+cloud[:,1])*np.sin(u/2)
                    cloud[:,1]=(2+cloud[:,1])*np.cos(u/2)-2
                if kind=='branch':cloud=np.vstack([cloud,np.c_[cloud[:,1]+1,abs(u),cloud[:,2]]])
                clouds.append(cloud+rng.normal(0,.0008,cloud.shape))
            trial(kind,clouds,seed)
    table('pcl.csv','scene,seed,frames,observed_frames,observations,x_axes,y_axes,supported',res)
    print(res)
if __name__=='__main__':
    if sys.argv[1]=='pcl':pcl_test(Path(sys.argv[2]))
    else:gas_test(Path(sys.argv[2]),sys.argv[1]=='random')

