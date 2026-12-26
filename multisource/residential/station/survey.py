"""Private Sunray SITL only. ENU coordinates relative to the launch pad."""
import os,sys,time
sys.path.append("/usr/lib/python3/dist-packages")
import rospy
import numpy as np
from pathlib import Path
from std_msgs.msg import Float32
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Imu,PointCloud2
from nav_msgs.msg import Odometry
from mavros_msgs.msg import State
from mavros_msgs.srv import SetMode,CommandBool
import json,csv
from scipy.spatial.transform import Rotation

assert os.environ['ROS_MASTER_URI']=='http://127.0.0.1:11806'
assert Path.cwd().parent==Path.home()/'sunray-lab' and Path.cwd().name.startswith('fleet-')
assert 'Simulator connected on TCP port 4560' in Path(os.environ['RUN_LOG'],'vehicle.log').read_text()
rospy.init_node('sunray_sitl_patrol')
for _ in range(200):
    if rospy.has_param("/mavros/fcu_url"):break
    time.sleep(.1)
assert rospy.get_param('/use_sim_time') and rospy.get_param('/mavros/fcu_url')=='udp://127.0.0.1:14540@127.0.0.1:14580'
now=rospy.get_time
home=np.array([0.,0.,.041])
target=home+[0,0,1.]
def vec(p):return np.array([p.x,p.y,p.z])
def pose(x):
    m=PoseStamped()
    m.header.frame_id='map'
    m.header.stamp=rospy.Time.now()
    m.pose.position.x,m.pose.position.y,m.pose.position.z=x
    m.pose.orientation.w=1
    return m
data={}
def sub(name,typ):
    return rospy.Subscriber('/mavros/'+name,typ,lambda m:data.update({name:m}),queue_size=1)
subs=[sub('state',State),sub('local_position/odom',Odometry),sub('imu/data',Imu)]
def state():return data['state']
def fused(m):
    data['body']=(m.pose,None,m.header.stamp.to_sec())
subs.append(rospy.Subscriber('/district/pose',PoseStamped,fused,queue_size=1))
subs.append(rospy.Subscriber('/district/forward',Float32,lambda m:data.update({'range':m.data}),queue_size=1))
def pos():return vec(data['body'][0].position)
setpoint=rospy.Publisher('/mavros/setpoint_position/local',PoseStamped,queue_size=2)
mode=rospy.ServiceProxy('/mavros/set_mode',SetMode)
arm=rospy.ServiceProxy('/mavros/cmd/arming',CommandBool)
def tick(ev):
    if "body" in data and now()-data["body"][2]<.25 and "local_position/odom" in data:
        local=vec(data["local_position/odom"].pose.pose.position)
        setpoint.publish(pose(target-home+np.clip(local+home-pos(),-.18,.18)))
timer=rospy.Timer(rospy.Duration(.04),tick)
def wait(test,limit):
    start=now()
    while not test():
        if now()-start>limit:raise TimeoutError(str(data.get('state')))
        rospy.sleep(.1)
def launch():
    wait(lambda:all(k in data for k in ("body","range","state","imu/data","local_position/odom")) and state().connected and now()>12,50)
    rospy.sleep(2)
    print('ODOM',vec(data['local_position/odom'].pose.pose.position),'IMU',data['imu/data'].orientation)
    for i in range(12):
        print(now(),state().mode,pos())
        if state().armed and state().mode=='OFFBOARD':break
        if state().mode!='OFFBOARD':print(mode(0,'OFFBOARD'))
        else:print(arm(True))
        rospy.sleep(1.5)
    wait(lambda:state().armed and pos()[2]>.9,14)
    rospy.sleep(4)
    samples=[]
    for i in range(30):
        samples.append(pos())
        rospy.sleep(.1)
    print('HOVER',np.mean(samples,0),np.std(samples,0))
    np.savetxt('hover.csv',samples,delimiter=',')
    assert np.max(np.abs(np.mean(samples,0)-target))<.24
def land():
    print('LAND',now(),pos())
    print(mode(0,'AUTO.LAND'))
    wait(lambda:not state().armed and 0.0<pos()[2]<.105,32)
    print('DISARMED',pos())
from traj_utils.msg import Bspline
from scipy.interpolate import BSpline
events=[]
trace=[]
curves=[]
used=0
goalpub=rospy.Publisher('/goal_1',PoseStamped,queue_size=1)
def event(name,*args):
    e=[now(),name,*args]
    events.append(e)
    print(*e,flush=True)
    Path('events.json').write_text(json.dumps(events,indent=2))
def spline(m):
    pts=np.array([vec(v) for v in m.pos_pts])
    if len(pts)<=m.order or not np.isfinite(pts).all() or len(m.knots)!=len(pts)+m.order+1:return
    stop=np.max(np.linalg.norm(pts-pts[0],axis=1))<1e-5
    curves.append((now(),None if stop else BSpline(m.knots,pts,m.order)))
subs.append(rospy.Subscriber('/drone_0_planning/bspline',Bspline,spline,queue_size=3))
def go(goal,label,collect=False,planner=True):
    global used
    goal=np.array(goal,float)
    path=[goal]
    event('plan',label,[q.tolist() for q in path])
    for k,g in enumerate(path):
        sent=-100;start=now()
        while now()-start<85:
            x=pos();t=now();delta=g-x
            if state().mode!='OFFBOARD' or not state().armed or now()-data['body'][2]>.35:raise RuntimeError('stale pose or lost offboard')
            if abs(x[0])>1.55 or abs(x[1])>21 or x[2]>7.75 or x[2]<.09:raise RuntimeError('flight envelope')
            if x[2]>.85 and data['range']<.76:raise RuntimeError('depth proximity')
            if collect:trace.append([t,*x])
            stop=bool(planner and curves and curves[-1][1] is None)
            if np.linalg.norm(delta)<.115 and not stop:
                target[:]=g
                event('arrive' if k==len(path)-1 else 'bypass',label,g.tolist(),x.tolist())
                rospy.sleep(.28);break
            if planner and t-sent>3.5:
                msg=pose(g);msg.header.frame_id='world';goalpub.publish(msg);sent=t
            step=delta*min(1.,.49/max(1e-6,np.linalg.norm(delta)))
            step[2]=np.clip(delta[2],-.38,.43)
            if not planner:step[2]=np.clip(delta[2],-.19,.19)
            if stop:
                step[:]=0
            elif planner and curves and curves[-1][0]>=sent-.01:
                ts,b=curves[-1]
                if b is not None:
                    p=b(min(b.t[-b.k-1],b.t[b.k]+t-ts+.78))-x
                    if p@delta>0 and np.linalg.norm(p-step)<.23:
                        step=.48*p+.52*step;used+=1
            target[:]=x+step
            log.writerow([t,*x,*target,data['range'],label,len(curves),used,int(stop)])
            rospy.sleep(.06)
        else:raise TimeoutError(label)

def follow_edge(direction,limit,folder):
    # Only extend over a horizontally observed line, below the overhanging foliage.
    from features import features,header
    name='extension_left' if direction<0 else 'extension_right'
    for i in range(5):
        line=header(features(folder/'tracks.csv'))
        if not line:break
        boundary=line['a' if direction<0 else 'b'][1]
        current=pos()[1]
        advance=min(1.15,(limit-current)*direction,(boundary-current)*direction-.30)
        if advance<.20:break
        event('extension',name,float(boundary),float(advance))
        go([0,current+advance*direction,1.39],name+'_'+str(i))
        rospy.sleep(.45)

if __name__=='__main__':
    log=csv.writer(open('flight.csv','w',buffering=1));log.writerow('t,x,y,z,tx,ty,tz,forward,label,splines,used,stop'.split(','))
    try:
        launch()
        # Bounded two-height survey in local coordinates. No pipe waypoints.
        north='north' in sys.argv
        end=13.4 if north else 3.0 if 'short' in sys.argv else 13.
        level=2.18 if north else 2.83
        folder=Path(os.environ['RUN_LOG'])
        if north and 'compact' not in sys.argv:
            go([0,0,1.39],'rack_search')
            rospy.sleep(1.6)
            follow_edge(-1,-1.0,folder)
            go([0,0,1.39],'return_from_left')
        go([0,0,level],'start')
        if 'explore' in sys.argv and not north:
            from explore import next_view
            budget=end
            for index in range(22):
                for retry in range(5):
                    view=next_view(folder/'tracks.csv',float(pos()[1]),budget)
                    if view:break
                    rospy.sleep(.4)
                if not view:break
                event('next_view',view)
                go([0,view['y'],view['height']],'survey_low',True)
            end=float(pos()[1])
            event('frontier_stop',end,'budget' if end>budget-.30 else 'no_support')
            if end<1.:raise RuntimeError('no observed corridor')
        else:
            go([0,end,level],'survey_low',True)
        from features import features,gas_experiment
        folder=Path(os.environ['RUN_LOG'])
        lines=features(folder/'tracks.csv')
        report=gas_experiment(lines,trace,folder,'clean' in sys.argv)
        if report is not None:
            event('synthetic_sources',report['points'])
        if north and 'compact' not in sys.argv:
            go([0,end,1.39],'lower')
            follow_edge(1,end+1.0,folder)
            go([0,end,1.39],'return_from_right')
        if 'review' in sys.argv and report:
            # Inspect each inferred maximum on the way back along the measured header.
            for i,(_,y,z) in enumerate(reversed(report['points'])):
                go([0,y,z+.25],'revisit_'+str(i+1))
                rospy.sleep(.6)
            if not north:go([0,end,2.83],'resume')
        if not north:
            go([0,end,6.67],'climb')
            if 'east' in sys.argv:
                # Complete the upper pass with a diagonal descent by the trees.
                go([0,1.65,6.67],'survey_high')
                go([0,0,4.8],'tree_descent')
            else:go([0,0,6.67],'survey_high')
        else:
            go([0,0,2.15],'rack_return')
        go([0,0,1.],'home')
        go([0,0,.37],'approach',planner=False)
        rospy.sleep(1)
        event('complete',len(curves),used)
    finally:
        if 'state' in data and state().armed:land()
