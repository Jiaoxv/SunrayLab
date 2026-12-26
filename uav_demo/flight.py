"""Local PX4 SITL only. Project virtual landmarks from estimated position."""
import sys,time,json,os,csv
from pathlib import Path
import numpy as np
from pymavlink import mavutil
pid=int(sys.argv[1])
def check():
    assert Path('/proc/%d/exe'%pid).resolve()==(Path.home()/'sunray-lab/px4/build/px4_sitl_default/bin/px4').resolve()
check()
W,B,V,C=map(np.array,json.loads(Path(__file__).with_name('policy.js').read_text().split('=',1)[1].strip()[:-1]))
def observe(n,e,h,cmd):
    # Downward synthetic RGB plane, 90 deg field of view
    pix=np.zeros((65,65,6))+.15
    pix[:,:,3:]=[float(k in cmd) for k in '红蓝黄']
    for x,y,rgb in [(2,-2,[1,.12,.18]),(2,2,[.08,.43,1]),(-2,1,[1,.84,.04])]:
        i,j=round(32-32*(x-n)/h),round(32+32*(y-e)/h)
        if 0<=i<65 and 0<=j<65:pix[i,j,:3]=rgb
    s=(np.maximum(0,pix@W.T+B)@V.T+C)[:,:,0]
    i,j=np.unravel_index(s.argmax(),s.shape)
    if s[i,j]<8:raise RuntimeError('No target')
    return (32-i)*h/32,(j-32)*h/32
m=mavutil.mavlink_connection('udpin:127.0.0.1:14540',source_system=246)
hb=m.wait_heartbeat(timeout=25)
assert hb and hb.get_srcSystem()==1
def command(code,*args):
    check()
    assert m.clients=={('127.0.0.1',14580)},m.clients
    m.mav.command_long_send(1,1,code,0,*(list(args)+[0]*(7-len(args))))
def setpoint(n,e,h):
    assert m.clients=={('127.0.0.1',14580)}
    m.mav.set_position_target_local_ned_send(0,1,1,1,3576,n,e,-h,0,0,0,0,0,0,0,0)
start=time.monotonic()
stage=0
since=start
last=0
goal=(0,0,5)
phases=['准备','起飞','靠近红标','靠近蓝标','靠近黄标','返航','降落']
with open(sys.argv[2],'w',encoding='utf-8-sig',newline='') as f:
    log=csv.writer(f)
    log.writerow(['time','phase','north','east','height','goal_n','goal_e','goal_h'])
    while True:
        now=time.monotonic()
        if now-since>40:raise TimeoutError(phases[stage])
        pos=m.recv_match(type='LOCAL_POSITION_NED',blocking=True,timeout=3)
        if pos is None:raise RuntimeError('No position')
        if now-last<.045:continue
        last=now
        n,e,h=pos.x,pos.y,-pos.z
        if stage==0 and now-start>9:
            command(176,1,6)
            command(400,1)
            stage=1
            since=now
        if stage==1 and h<.15 and now-since>3 and int((now-since)*10)%20==0:
            command(176,1,6)
            command(400,1)
        if 2<=stage<=4:
            dn,de=observe(n,e,h,phases[stage])
            goal=(n+dn,e+de,5)
        if stage==5:goal=(0,0,5)
        if stage<6:setpoint(*goal)
        else:goal=(0,0,0)
        log.writerow([round(now-start,2),phases[stage],*map(lambda x:round(x,3),(n,e,h,*goal))])
        if stage==6:
            if now-since>3 and not (m.messages['HEARTBEAT'].base_mode & 128):
                print('Touchdown',n,e,h)
                break
        elif stage and abs(h-5)<.55 and np.linalg.norm(np.array(goal[:2])-[n,e])<.20 and np.linalg.norm([pos.vx,pos.vy,pos.vz])<.25 and now-since>2:
            print(phases[stage],n,e,h)
            stage+=1
            since=now
            if stage==6:
                command(21,0,0,0,float('nan'),float('nan'),float('nan'),0)



