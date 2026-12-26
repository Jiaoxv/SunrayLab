"""Cross-flight lidar registration for perpendicular, level facades."""
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from scipy.signal import fftconvolve
from pathlib import Path
from slam import voxel

def returns(folder,delta=None):
    frames=[]
    for k,path in enumerate(sorted(folder.glob('frame_*.npz'))):
        with np.load(path) as f:
            p=f['p']
            if delta:p[1]+=delta.get(k,0)
            q=Rotation.from_quat(f['rotation']).apply(f['scan'])+p
            frames.append(q[(q[:,2]>.35)&(q[:,2]<10)])
    return voxel(np.vstack(frames),.095)

def coarse(a,b,res=.15):
    def grid(p):
        cells=np.floor(p/[res,res,.25]).astype(int)
        start=np.min(cells[:,:2],axis=0)
        cells[:,:2]-=start
        im=np.zeros(tuple(cells.max(0)+1)[:2]+(40,),dtype='f4')
        im[tuple(cells.T)]=1
        return im,start
    left,la=grid(a);right,lb=grid(b)
    scores=fftconvolve(left,right[::-1,::-1],axes=(0,1)).sum(axis=2)
    top=np.unravel_index(scores.argmax(),scores.shape)
    return np.r_[(np.array(top)+la-lb-np.array(right.shape[:2])+1)*res,0],float(scores[top])

def match(a,b):
    # a is fixed; translation maps b to a. Vertical datum is the measured floor.
    t,count=coarse(a,b,.12)
    tree=cKDTree(a)
    for threshold in (.30,.20,.14,.11):
        for _ in range(9):
            d,i=tree.query(b+t,distance_upper_bound=threshold)
            good=d<threshold
            if good.sum()<90:raise ValueError('insufficient overlap')
            delta=np.median(a[i[good]]-b[good]-t,axis=0);delta[2]=0
            t+=delta
            if np.linalg.norm(delta)<.001:break
    return t,dict(votes=round(count),matches=int(good.sum()),median=float(np.median(d[good])))
def solve(folders,processed):
    """Inputs ordered west/east/north. Only use known orthogonal heading classes."""
    if len(folders)!=3:raise ValueError('expected west, east, north')
    scans=[];poses=[]
    for f,angle in zip(folders,[0,180,-90]):
        rot=Rotation.from_euler('z',angle,degrees=True)
        scans.append(rot.apply(returns(f,processed[f][1])))
        pos=[]
        for file in sorted(f.glob('frame_*.npz')):
            with np.load(file) as packet:pos.append(packet['p'])
        poses.append(rot.apply(pos))
    pairs=[];checks=[]
    for k in (0,1):
        a,b=scans[k],scans[2]
        # Select overlap using only local travel extents and adjacency.
        ys=poses[k][:,1].max()
        xs=poses[2][:,0].min() if k==0 else poses[2][:,0].max()
        shifts=[]
        for margin in (2.,3.):
            q=a[a[:,1]>ys-margin]
            r=b[b[:,0]<xs+margin] if k==0 else b[b[:,0]>xs-margin]
            shift,stat=match(q,r)
            shifts.append(shift)
        if np.linalg.norm(shifts[0]-shifts[1])>.18:raise ValueError('ambiguous overlap')
        pairs.append(shift)
        checks.append(dict(stat,translation=shift.tolist(),repeat_m=float(np.linalg.norm(shifts[0]-shift))))
    return [np.zeros(3),pairs[0]-pairs[1],pairs[0]],checks
