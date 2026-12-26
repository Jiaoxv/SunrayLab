"""SITL-only adapter, called after the original guard and launch sequence."""
import numpy as np
from pipe_route import recent,Rotation,read
from blind_policy import evidence,choice,world,closed

def run(folder,pos,now,go,rotate,event,sleep,check):
    import os
    review=None
    if os.getenv('VOLUME_TRIAL'):
        from volume_review import Review
        if os.getenv('MULTI_TRIAL'):
            from multi_review import MultiReview as Review
        review=Review(pos,now)
    yaw=0.
    sign=1
    def observe(since,tries=6):
        for _ in range(tries):
            check()
            h=evidence(recent(folder,max(since,now()-4.2),yaw),pos(),yaw,sign)
            if h:return h
            sleep(.42)
    go('search_height',0,0,2.48)
    for k in range(4):
        start=now()-.45
        h=observe(start,11)
        if h and h["lo"]-.5<=h["u"]<=h["hi"]+.5:break
        h=None
        if k!=3:
            yaw+=np.pi/2
            rotate(yaw)
    if not h:raise RuntimeError('no observed header within search radius')
    sign=1 if h['hi']-h['u']>=h['u']-h['lo'] else -1
    h=observe(start)
    if not h:raise RuntimeError('lost first header')
    first=h.copy();initial=yaw;origin=h['u']
    event('found',dict(**h,yaw=yaw,sign=sign))
    bends=[];probes=0
    for step in range(90):
        if h is None:raise RuntimeError('cannot reacquire observed header')
        if bends and closed(yaw,first,h,origin,initial,sign):
            event('joined',dict(**h,yaw=yaw))
            go('free_close',*world(yaw,sign,h['x']-2.7,origin,h['z']))
            go('free_home',0,0,2.45)
            go('home',0,0,1.05)
            go('approach',0,0,.37,.19)
            sleep(1)
            event('complete','blind')
            return
        if review and review.inspect(folder,h,start,yaw,sign,go,now,event,sleep):
            h=observe(now()-1.,10)
            continue
        kind,u=choice(h)
        event('sense',dict(**h,yaw=yaw,decision=kind,target=u))
        if kind=='corner':
            p=world(yaw,sign,h['x'],u,h['z'])
            if any(np.linalg.norm(p-b)<.8 for b in bends):raise RuntimeError('unresolved revisit')
            bends.append(p)
            event('bend',dict(point=p.tolist(),yaw=yaw,sign=sign))
            go('free_out',*world(yaw,sign,h['x']-2.7,u+2.7,h['z']),speed=.76)
            yaw-=sign*np.pi/2
            rotate(yaw)
            local=Rotation.from_euler('z',-yaw).apply(p)
            start=now()
            go('free_enter',*world(yaw,sign,local[0]-2.7,sign*local[1]+1.04,h['z']),speed=.7)
            probes=0
        else:
            probes=probes+1 if kind=='probe' else 0
            if probes>2:
                event('seek_corner',dict(u=h['hi']))
                edge=h['hi']
                go('free_look',*world(yaw,sign,h['x']-2.7,edge+1.65,h['z']),speed=.45)
                t0=now()
                rotate(yaw-sign*np.pi/4)
                sleep(3.6)
                q=recent(folder,t0,yaw);q[:,1]*=sign
                from pipe_route import elbow
                fit=elbow(q,h)
                if not fit or abs(fit['edge']-edge)>.55:raise RuntimeError('unconfirmed gap')
                h['edge']=fit['edge']
                continue
            go('free_'+kind,*world(yaw,sign,h['x']-1.7,u,h['z']),speed=.84)
        h=observe(start,9)
    raise RuntimeError('search budget exhausted')
