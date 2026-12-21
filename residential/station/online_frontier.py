"""Consume each committed sensor frame once, in temporal order."""
from frontier import Frontier,read,Rotation,np
class Stream:
    def __init__(self,folder):
        self.folder=folder
        self.policy=Frontier()
        self.last=''
    def poll(self,axis):
        if len(self.policy.events)>axis:return self.policy.events[axis]
        for path in sorted(self.folder.glob('frame_*.npz')):
            if path.name<=self.last:continue
            t,q=read(path)
            with np.load(path) as f:
                yaw=Rotation.from_quat(f['rotation']).as_euler('xyz')[2]
                self.policy.update(t,f['p'],yaw,q)
            self.last=path.name
            if len(self.policy.events)>axis:
                hit=self.policy.events[axis]
                if hit['kind']!=('drop' if axis==2 else 'corner'):
                    raise RuntimeError('unexpected network topology')
                return hit
        return None
def endpoint(hit,angle,clearance):
    value=Rotation.from_euler('z',-angle).apply(hit['point'])[1]
    return float(value-clearance)
