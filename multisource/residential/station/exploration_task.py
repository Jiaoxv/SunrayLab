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
heading=0.
target=home+[0,0,1.]
def vec(p):return np.array([p.x,p.y,p.z])
def pose(x):
    m=PoseStamped()
    m.header.frame_id='map'
    m.header.stamp=rospy.Time.now()
    m.pose.position.x,m.pose.position.y,m.pose.position.z=x
    m.pose.orientation.z=np.sin(heading/2);m.pose.orientation.w=np.cos(heading/2)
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
log=csv.writer(open('flight.csv','w',buffering=1))
log.writerow('t,x,y,z,tx,ty,tz,forward,label,splines,used,stop'.split(','))
events=[]
def event(name,label):
    events.append([now(),name,label,pos().tolist()])
    Path('events.json').write_text(json.dumps(events,indent=1))
    print(round(now(),2),name,label,pos().round(3),flush=True)
def check():
    if not state().armed or state().mode!='OFFBOARD' or now()-data['body'][2]>.35:raise RuntimeError('lost odometry or mode')
    if data['range']<.58:raise RuntimeError('near obstacle')
    if np.any(abs(pos())>[34,24,7.6]):raise RuntimeError('envelope')
from corridor import obstruction,settled
from cloud_nav import steer
cloud_mode='cloud' in sys.argv
navlog=csv.writer(open('navigation.csv','w',buffering=1)) if cloud_mode else None
if navlog:navlog.writerow('t,label,age,x,y,gx,gy,step_x,step_y,clearance,offset'.split(','))
from sensor_msgs.point_cloud2 import read_points
def nearby(m):
    pts=np.array(list(read_points(m,field_names=('x','y','z'),skip_nans=True))).reshape(-1,3)
    data['nearby']=(m.header.stamp.to_sec(),pts)
subs.append(rospy.Subscriber('/district/nearby',PointCloud2,nearby,queue_size=1))
def go(label,x,y,z,speed=.81,observe=None):
    g=np.array([x,y,z]);t=now()
    event('plan',label)
    review=label.startswith('review_')
    along=0 if 'north' in label else 1
    hold=None;clear_since=None;stable=None
    next_poll=t
    navigating=label.startswith("free_") or cloud_mode and label in ('nw_search','nw','north_entry','ne','east_entry',
        'ne_back','north_back','west_back','north_retrace','home')
    blocked=None
    while now()-t<95:
        check()
        if observe and now()>=next_poll:
            new_goal=observe()
            next_poll=now()+.16
            if new_goal is not None:
                g=new_goal
                observe=None
        e=g-pos()
        if label!='approach' and pos()[2]<.52:raise RuntimeError('low altitude')
        # Lateral protection during low and upper inspection passes.
        distance=np.linalg.norm(e[:2])
        if ('_scan' in label or review or '_high' in label or '_repeat' in label) and (distance>.22 or hold is not None):
            stamp,pts=data.get('nearby',(-100,[]))
            hazard=now()-stamp>.34 or obstruction(pts,e[:2]/max(.001,distance),min(1.95,distance+.48))
            if hazard:
                clear_since=None
                if hold is None:
                    hold=pos().copy();event('brake',label)
            if hold is not None:
                target[:]=hold
                if not hazard:
                    if clear_since is None:clear_since=now()
                    if now()-clear_since>.65:
                        hold=None;event('resume',label)
                rospy.sleep(.055);continue
        cap=min(speed,.29) if review and abs(e[along])<.7 else speed
        step=np.clip(e,-cap,cap)
        step[2]=np.clip(e[2],-.35,.42)
        if label=='approach':step[2]=np.clip(e[2],-.19,.19)
        if navigating and distance>.16:
            stamp,pts=data.get('nearby',(-100,[]))
            age=now()-stamp
            route=steer(pts,e[:2],cap) if 0<=age<.34 else None
            if route is None:
                if blocked is None:
                    blocked=pos().copy()
                    event('nav_hold',label)
                target[:]=blocked
                rospy.sleep(.08)
                continue
            if blocked is not None:event('nav_resume',label)
            blocked=None
            step[:2],gap,offset=route
            navlog.writerow([now(),label,age,*pos()[:2],*g[:2],*step[:2],gap,offset])
        target[:]=pos()+step
        trace.append([now(),*pos()])
        log.writerow([now(),*pos(),*target,data['range'],label,0,0,0])
        arrived=np.linalg.norm(e)<.17
        if review:
            vel=vec(data['local_position/odom'].twist.twist.linear)
            # Body speed norm is invariant to yaw.
            if settled(e,along,np.linalg.norm(vel[:2])):
                if stable is None:stable=now()
                arrived=now()-stable>.2
            else:
                stable=None;arrived=False
        if arrived:
            target[:]=g;event('arrive',label);rospy.sleep(.55);return
        rospy.sleep(.07)
    raise TimeoutError(label)
def rotate(angle):
    global heading
    for a in np.linspace(heading,angle,65):
        check();heading=a;rospy.sleep(.065)
    rospy.sleep(1.2);event('turn',float(angle))
from pipe_route import recent,line,elbow
from features import gas_experiment
folder=Path(os.environ['RUN_LOG'])
from online_frontier import Stream,endpoint
from chain_route import ChainStream,base_gap
dynamic='chain' in sys.argv
stream=ChainStream(folder) if dynamic else Stream(folder)
trace=[]
reports=[]
from vertical_frontier import request
plans={}
def inspect(side,start,limit,lateral,level,clearance):
    # Forward inspection in body-aligned coordinates. Only proceed over observed pipe.
    R=Rotation.from_euler('z',heading)
    trace.clear()
    first=now()-2.5
    stream.last="frame_%08d.npz"%int(1000*first)
    observations=[]
    axis=round(-heading/(np.pi/2))
    goal=limit
    hit=None
    def observe():
        nonlocal hit,goal
        if hit is not None:return None
        hit=stream.poll(axis)
        if hit is None:return None
        goal=min(limit,endpoint(hit,heading,clearance))
        event('frontier',dict(hit,stop=goal,limit=limit))
        return R.apply([lateral,min(y,goal),level])
    for j in range(15):
        current=R.inv().apply(pos())[1]
        if hit is None:
            hit=stream.poll(axis)
            if not hit and limit-current<.38:
                for _ in range(6):
                    rospy.sleep(.32)
                    hit=stream.poll(axis)
                    if hit:break
            if not hit and limit-current<.38 and axis!=2:
                # Observe from above and below a potentially occluding horizontal.
                for hgt in [1.48,3.15]:
                    event('change_view',hgt)
                    go(side+'_change_view',*R.apply([lateral,min(limit,current),hgt]),speed=.35)
                    hit=stream.poll(axis)
                    if hit:break
            if hit:
                goal=min(limit,endpoint(hit,heading,clearance))
                event('frontier',dict(hit,stop=goal,limit=limit))
        if goal-current<.32:break
        for retry in range(6):
            q=recent(folder,max(first,now()-6),heading)
            h=line(q)
            if h and h['hi']>current+.6:break
            rospy.sleep(.3)
        if not h or h['hi']<current+.6:raise RuntimeError('unsupported '+side)
        observations.append(h)
        y=min(current+2.3,goal,h['hi']-.26)
        event('advance',dict(side=side,y=y,**h))
        view_height=1.88 if axis==1 and limit-y<3.6 and not hit else level
        go(side+'_scan',*R.apply([lateral,y,view_height]),observe=observe)
        if hit and goal-R.inv().apply(pos())[1]<.32:
            current=R.inv().apply(pos())[1]
            break
    if not observations or goal-R.inv().apply(pos())[1]>.45:raise RuntimeError('short scan')
    if hit is None:raise RuntimeError('no confirmed terminal feature before safety bound '+side)
    event('arrive',side)
    x=float(np.median([h['x'] for h in observations]))
    z=float(np.median([h['z'] for h in observations]))
    segment=dict(axis='y',a=[x,min(h['lo'] for h in observations),z],b=[x,max(h['hi'] for h in observations),z])
    if 'vertical' in sys.argv:
        plans[side]=request(folder,first,heading,x,z,start,goal)
        event('vertical',dict(side=side,**plans[side]))
    local=[[r[0],*R.inv().apply(r[1:])] for r in trace]
    sub=folder/side;sub.mkdir(exist_ok=True)
    result=gas_experiment([segment],local,sub,clean='clean' in sys.argv,seed=807+len(reports),gusts=cloud_mode,wind_std=.002 if 'calibrated' in sys.argv else .035)
    if not result:raise RuntimeError('insufficient gas observations')
    points=[R.apply(p).tolist() for p in result['points']]
    reports.append(dict(side=side,t=now(),points=points))
    (folder/'alerts.json').write_text(json.dumps(reports,indent=2))
    event('estimate',dict(side=side,points=points))
    if dynamic and hit['kind']=='drop':
        if base_gap(folder,hit["point"]):
            event('base_gap',dict(side=side,point=hit['point']))
            go(side+'_base_scan',*R.apply([lateral,goal,1.28]),speed=.35)
            for _ in range(7):
                check()
                rospy.sleep(.65)
            go(side+'_base_up',*R.apply([lateral,goal,level]),speed=.35)
    for i,p in enumerate(reversed(result['points'])):
        go('review_'+side+'_'+str(i),*R.apply([lateral,p[1],level]))
        rospy.sleep(.45)
    go(side+'_reset',*R.apply([lateral,start,level]))
    return float(min(current,goal)),hit

def corner(name,begin):
    for _ in range(5):
        q=recent(folder,begin,heading)
        hit=elbow(q,line(q))
        if hit is not None:
            event('elbow',dict(side=name,**hit))
            return hit['edge']
        rospy.sleep(.35)
    raise RuntimeError('corner not observed '+name)
def sweep(side,lateral,start,end):
    R=Rotation.from_euler('z',heading)
    plan=plans.get(side,dict(passes=[6.55],lo=start,hi=end))
    lo=max(start,plan.get('lo',start))
    hi=min(end,plan.get('hi',end))
    if not plan['passes'] or hi<=lo:return
    def move(label,u,z):
        go(side+'_'+label,*R.apply([lateral,u,z]),speed=.4 if side=='east' and label=='up' and len(plan['passes'])==1 else .63)
    if len(plan['passes'])==2:
        mid=plan['passes'][0]
        move('mid_scan_entry',lo,mid)
        move('mid_scan',hi,mid)
        move('up',hi,plan['passes'][1])
        move('high',lo,plan['passes'][1])
    else:
        move('up',lo,6.55)
        move('high',hi,6.55)

def run():
    launch()
    go('west_start',0,0,2.8)
    west_end,west_hit=inspect('west',0,13.5,0,2.8,3.95)
    sweep('west',0,0,west_end-1.1)
    if 'vertical' in sys.argv:
        go('west_down',0,0,2.8)
        go('west_repeat',0,west_end-1.1,2.8)
    go('nw_low',0,west_end+.95,1.05,.39)
    begin=now()
    go('nw_search',0,west_hit['point'][1]-1.28,1.05,.48)
    nw=corner('nw',begin)
    if abs(nw-west_hit['point'][1])>.55:raise RuntimeError('inconsistent NW observations')
    y=.7*nw+.3*west_hit['point'][1]+.93
    if not 17.35<y<18.12:raise RuntimeError('outside north corridor')
    go('nw',0,y,1.05,.48)
    rotate(-np.pi/2)
    go('north_entry',5,y,1.05,.43)
    go('north_start',6,y+1.72,2.35)
    north_end,north_hit=inspect('north',6,22.8,-y-1.72,2.35,3.4)
    go('north_repeat',north_end,y+1.72,1.9)
    begin=now()-5
    go('north_exit',north_hit['point'][0]-2.45,y,1.05)
    ne=corner('ne',begin)
    if abs(ne-north_hit['point'][0])>.55:raise RuntimeError('inconsistent NE observations')
    x=.7*ne+.3*north_hit['point'][0]+2.92
    if not 27.2<x<28.9:raise RuntimeError('outside east corridor')
    go('ne',x,y,1.05,.43)
    rotate(-np.pi)
    go('east_entry',x,13.3,1.05,.48)
    go('east_start',x,12.6,2.8)
    east_end,east_hit=inspect('east',-12.6,.65,-x,2.8,1.10)
    sweep('east',-x,-11.25,east_end-1.25)
    go('east_down',x,11.25 if 'vertical' in sys.argv else 1.25-east_end,2.8)
    go('east_return',x,12.6,2.8)
    go('ne_low',x,13.3,1.05)
    go('ne_back',x,y,1.05,.48)
    rotate(-np.pi/2)
    go('north_back',0,y,1.05,.62)
    rotate(0.)
    go('west_back',0,13,1.05,.48)
    go('home',0,0,1.05)
    go('approach',0,0,.37,.19)
    rospy.sleep(1)
    event('complete','adaptive')
def run_chain():
    from chain_route import follow
    launch()
    if cloud_mode:
        from cloud_mission import execute
        outcome=execute(go,inspect,corner,sweep,rotate,event,now)
        go('home',0,0,1.05)
        go('approach',0,0,.37,.19)
        rospy.sleep(1)
        event('complete' if outcome=='return' else 'incomplete','cloud')
        return
    lane={}
    def scan(side):
        if side=='west':
            go('west_start',0,0,2.8)
            end,hit=inspect(side,0,13.5,0,2.8,3.95)
            sweep(side,0,0,end-1.1)
            go('west_down',0,0,2.8)
        elif side=='north':
            y=lane['north']
            go('north_start',6,y+1.72,2.35)
            end,hit=inspect(side,6,22.8,-y-1.72,2.35,3.4)
        elif side=='east':
            x=lane['east']
            go('east_start',x,12.6,2.8)
            end,hit=inspect(side,-12.6,.65,-x,2.8,1.10)
            sweep(side,-x,-11.25,end-1.25)
            go('east_down',x,11.25,2.8)
            go('east_return',x,12.6,2.8)
        else:raise RuntimeError('unknown corridor')
        return end,hit

    def transfer(side,dest,end,hit):
        if dest=='north':
            go('west_repeat',0,end-1.1,2.8)
            go('nw_low',0,end+.95,1.05,.39)
            begin=now()
            edge=hit['point'][1]
            go('nw_search',0,edge-1.28,1.05,.48)
            nw=corner('nw',begin)
            y=.7*nw+.3*edge+.93
            if abs(nw-edge)>.55 or not 17.35<y<18.12:raise RuntimeError('NW cross-check')
            lane[dest]=y
            go('nw',0,y,1.05,.48)
            rotate(hit['next_yaw'])
            go('north_entry',5,y,1.05,.43)
        elif dest=='east':
            y=lane['north']
            go('north_repeat',end,y+1.72,1.9)
            begin=now()-5
            edge=hit['point'][0]
            go('north_exit',edge-2.45,y,1.05)
            ne=corner('ne',begin)
            x=.7*ne+.3*edge+2.92
            if abs(ne-edge)>.55 or not 27.2<x<28.9:raise RuntimeError('NE cross-check')
            lane[dest]=x
            go('ne',x,y,1.05,.43)
            rotate(hit['next_yaw'])
            go('east_entry',x,13.3,1.05,.48)

    def reverse(previous):
        y=lane['north']
        if previous=='north':
            x=lane['east']
            go('ne_low',x,13.3,1.05)
            go('ne_back',x,y,1.05,.48)
            rotate(-np.pi/2)
        else:
            if 'east' not in lane:go('north_retrace',5,y,1.05,.43)
            go('north_back',0,y,1.05,.62)
            rotate(0.)
            go('west_back',0,13,1.05,.48)
    outcome=follow(scan,transfer,reverse,event)
    go('home',0,0,1.05)
    go('approach',0,0,.37,.19)
    rospy.sleep(1)
    event('complete' if outcome=='return' else 'incomplete','chain')

try:
    if 'blind' in sys.argv:
        from blind_mission import run as explore_facades
        launch()
        explore_facades(folder,pos,now,go,rotate,event,rospy.sleep,check)
    elif dynamic:run_chain()
    else:run()
finally:
    try:
        if 'state' in data and state().armed:land()
    finally:
        timer.shutdown()
        timer.join(timeout=1.0)
