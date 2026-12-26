import sys
sys.path.insert(0, 'Sunray-Next/residential/station')
import numpy as np
import multi_review as mr
from unittest import mock
y=np.linspace(0,6,200)
rows=np.c_[y,y*0,y,y*0+2,.02+.10*(y/6.)**2]
z=np.linspace(2.3,4,160)
q=np.c_[z*0+3,z*0+5.6,z,np.arange(len(z))%8]
h=dict(x=3.,z=2.,u=6.,hi=6.0); yaw=0.; sign=1; wind=np.array([-1.,0.])
v=rows[:,-1]
print('global rising=', v[-3:].mean() > .82*v.max(), 'vmax=',v.max(),'last3=',v[-3:].mean())
rot=mr.Rotation.from_euler('z',-yaw)
along=sign*rot.apply(np.c_[rows[:,1],rows[:,2],rows[:,3]])[:,1]
print('shape at 5.6:', mr.local_shape(along,v,5.6,0.))
with mock.patch.object(mr,'WEAK_REVISIT',True):
    print('candidates:', mr.candidates(rows,q,h,yaw,sign,wind,[],[]))