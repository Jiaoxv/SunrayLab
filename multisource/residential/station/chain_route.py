"""SITL route selection. Keep the validated transit corridors separate from perception."""
from topology import Chain,Rotation,np,read

class ChainStream:
    def __init__(self,folder):
        self.folder=folder
        self.policy=Chain()
        self.last=''
    def poll(self,axis):
        for path in sorted(self.folder.glob('frame_*.npz')):
            if path.name<=self.last:continue
            t,q=read(path)
            with np.load(path) as f:
                yaw=Rotation.from_quat(f['rotation']).as_euler('xyz')[2]
                event=self.policy.update(t,f['p'],yaw,q)
            self.last=path.name
            if event:
                if np.cos(event['yaw']+axis*np.pi/2)<.99:raise RuntimeError('heading mismatch')
                k=event['kind']
                return dict(event,axis=axis,action=k,kind='corner' if k in ('right','left') else k)
        return None

def select(side,hit):
    action=hit['action']
    if action in ('drop','loop'):return 'return'
    if action not in ('right','left'):return 'hold'
    # Only use transitions for which an isolated transit has been established.
    angle=hit['next_yaw']
    if angle is None:return 'hold'
    if np.cos(angle-hit['yaw']-(-1 if action=='right' else 1)*np.pi/2)<.999:return 'hold'
    return {('west','right'):'north',('north','right'):'east'}.get((side,action),'hold')

def follow(scan,transfer,reverse,log):
    side='west'
    stack=[]
    while True:
        end,hit=scan(side)
        target=select(side,hit)
        log('route',dict(side=side,target=target,**hit))
        if target in ('hold','return'):break
        transfer(side,target,end,hit)
        stack.append(side)
        side=target
    while stack:reverse(stack.pop())
    return target

def missing_base(rows,point):
    # Require distinct frames below half a metre close to the detected downpipe.
    return sum(bool(len(q) and np.count_nonzero((np.linalg.norm(q[:,:2]-point[:2],axis=1)<.18)&
                 (q[:,2]>.02)&(q[:,2]<.5))>=2) for q in rows)<3

def base_gap(folder,point):
    paths=sorted(folder.glob('frame_*.npz'))[-16:]
    return missing_base([read(f)[1] for f in paths],point)
