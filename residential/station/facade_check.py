"""Postflight RGB-D support on the four sides of the Blender residential surface."""
import numpy as np,json
from pathlib import Path
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation,Slerp
from slam import pixels,EXTRINSIC

def surface(asset):
    data=np.fromfile(Path(__file__).with_name(asset+'.stl'),dtype=[('n','<f4',3),('v','<f4',(3,3)),('flags','<u2')],offset=84)
    v=data['v'].astype(float)
    lo=v.min((0,1));hi=v.max((0,1))
    v-=[*(lo[:2]+hi[:2])/2,lo[2]]
    a,b,c=v.transpose(1,0,2)
    cross=np.cross(b-a,c-a)
    area=np.linalg.norm(cross,axis=1)
    rng=np.random.default_rng(8)
    i=rng.choice(len(a),180000,p=area/area.sum())
    u,w=rng.random((2,len(i),1))
    points=a[i]+np.minimum(u,w)*(b-a)[i]+(1-np.maximum(u,w))*(c-a)[i]
    return cKDTree(points), (hi-lo)[:2]/2

def support(folder,fixture):
    tree,half=surface(fixture['asset'])
    ref=np.loadtxt(folder/'reference.csv',delimiter=',',skiprows=1)
    rot=Slerp(ref[:,0],Rotation.from_quat(ref[:,4:8]))
    bins=[set() for _ in range(4)]
    for path in sorted(folder.glob('frame_*.npz'))[::3]:
        with np.load(path) as f:
            t=float(f['td'])
            if not ref[0,0]<=t<=ref[-1,0] or not len(f['rgb']):continue
            d=f['depth'];r,g,b=f['rgb'].astype(float).transpose(2,0,1)
        mask=(d>.3)&(d<8)&~((r>60)&(r>1.42*g)&(g>2*b)&(g>18))
        if not mask.any():continue
        p=np.array([np.interp(t,ref[:,0],v) for v in ref[:,1:4].T])+fixture['pad']
        side=int(np.argmax(abs(p[:2]/half)))
        q=rot(t).apply((pixels(*d.shape)[mask]*d[mask,None]+EXTRINSIC)[::12])+p
        q=q[(q[:,2]>.45)&(q[:,2]<6.)&(q[:,side]*np.sign(p[side])>.35*half[side])]
        q=q[tree.query(q,distance_upper_bound=.12)[0]<.12]
        bins[2*side+int(p[side]>0)].update(map(tuple,np.floor(q[:,[1-side,2]]/.25).astype(int)))
    return dict(zip(['west','east','south','north'],map(len,bins)))
