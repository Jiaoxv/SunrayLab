"""Shared RGB-D / instruction encoder. Read-only, no flight-control dependencies."""
from pathlib import Path
from functools import lru_cache
import numpy as np

TASKS={'free_scan':'沿管巡检','free_enter':'进入转角','free_out':'驶出转角',
       'free_tracer_down':'下行复检','free_tracer_up':'上行复检','free_tracer_low':'低位复查',
       'free_tracer_align':'对齐立管','free_tracer_back':'退出复检','home':'返回起点',
       'search_height':'升至巡检高度','approach':'靠近管道','free_close':'闭环靠拢',
       'free_tracer_resume':'恢复巡检','free_home':'返回起点','free_look':'转向观察','free_probe':'探查边界'}
COMMANDS=list(dict.fromkeys(TASKS.values()))
VOCAB=sorted(set(''.join(COMMANDS)))
TEXT=np.array([[float(c in s) for c in VOCAB] for s in COMMANDS],np.float32)
def encode(rgb,depth,velocity,quat):
    if rgb.shape!=(120,160,3) or depth.shape!=(120,160):return None
    ok=np.isfinite(depth)&(depth>.25)&(depth<9)
    if ok.sum()<100:return None
    image=np.dstack([rgb.astype('f')/255,np.where(ok,depth/9,0),ok]).astype('f')
    image=image.reshape(6,20,8,20,5).mean((1,3)).ravel()
    x,y,z,w=quat
    inputs=np.r_[image,velocity,2*(w*z+x*y),1-2*(y*y+z*z)].astype('f')
    return inputs if np.isfinite(inputs).all() else None

@lru_cache(None)
def load():
    with np.load(Path(__file__).with_name('vla_weights.npz'),allow_pickle=False) as f:
        assert list(f['tasks'])==COMMANDS
        return dict(f)

def predict(inputs):
    m=load()
    a=np.column_stack([np.tile(inputs,(len(TEXT),1)),TEXT])
    a=np.clip((a-m['mu'])/m['sd'],-5,5)
    for i in range(3):
        a=a@m['w'+str(i)].T+m['b'+str(i)]
        if i<2:a=np.maximum(a,0)
    return a
