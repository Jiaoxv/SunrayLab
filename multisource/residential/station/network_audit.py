"""Post-flight only. Score visible pipe length independently of SLAM drift."""
import json,sys,csv
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation,Slerp
from slam import EXTRINSIC,pixels

def group(name):
    if name.startswith("main"):return "Header"
    if name.startswith("rise"):return "Rise"
    for tag in ('Rise','Tap','Header','Feed','north'):
        if tag in name:return tag
    raise ValueError(name)

class Coverage:
    def __init__(self,edges):
        self.edges=edges
        points=[];self.bins=[];self.owners=[];self.radii=[]
        for i,e in enumerate(edges):
            n=int(np.ceil(e['length']/.10))
            self.bins.append(np.zeros(n,dtype=int))
            u=(np.arange(n*10)+.5)/(n*10)
            points.extend(np.array(e['a'])+u[:,None]*(np.subtract(e['b'],e['a'])))
            self.owners.extend([(i,k//10) for k in range(n*10)])
            self.radii.extend([e['radius']]*len(u))
        self.tree=cKDTree(points)
        self.radii=np.array(self.radii)
        self.owners=np.array(self.owners)
        self.last=-np.inf
    def count(self,t,q):
        if t<=self.last:return
        self.last=t
        if not len(q):return
        d,k=self.tree.query(q)
        valid=abs(d-self.radii[k])<=.035
        for i,j in np.unique(self.owners[k[valid]],axis=0):
            self.bins[i][j]+=1
    def summary(self):
        rows=[]
        for e,h in zip(self.edges,self.bins):
            rows.append(dict(id=e['id'],group=group(e['id']),length=e['length'],
                observed=float(e['length']*np.mean(h>=3)),hits=h.tolist()))
        groups={}
        for tag in sorted(set(r['group'] for r in rows)) + ['all']:
            subset=[r for r in rows if tag=='all' or r['group']==tag]
            length=sum(r['length'] for r in subset)
            seen=sum(r['observed'] for r in subset)
            groups[tag]=dict(length=length,observed=seen,ratio=seen/length)
        return dict(groups=groups,edges=rows)

def audit(folder,layout=None):
    if (folder/'exit.txt').read_text().strip()!='0':raise ValueError('no completed simulation')
    if layout is None:layout=json.loads(Path(__file__).resolve().parents[1].joinpath('layout.json').read_text())
    pad=json.loads((folder/'pad.json').read_text())
    ref=np.loadtxt(folder/'reference.csv',delimiter=',',skiprows=1)
    r=Slerp(ref[:,0],Rotation.from_quat(ref[:,4:8]))
    world=Rotation.from_euler('z',pad['yaw'])
    score=Coverage(layout['edges'])
    frames=0
    for path in sorted(folder.glob('frame_*.npz')):
        with np.load(path) as f:
            t=float(f['td'])
            if t<ref[0,0] or t>ref[-1,0] or t<=score.last:continue
            rgb=f['rgb']
            if not len(rgb):continue
            d=f['depth']
        red,green,blue=rgb.astype(float).transpose(2,0,1)
        mask=(red>60)&(red>1.42*green)&(green>2*blue)&(green>18)&(d>.25)&(d<9)
        frames+=1
        if not mask.any():continue
        q=pixels(*d.shape)[mask]*d[mask,None]+EXTRINSIC
        p=np.array([np.interp(t,ref[:,0],v) for v in ref[:,1:4].T])
        score.count(t,world.apply(r(t).apply(q)+p)+pad['origin'])
    return dict(run=folder.name,frames=frames,**score.summary())

def save(folder,dest):
    data=audit(folder)
    dest.mkdir(parents=True,exist_ok=True)
    (dest/'coverage.json').write_text(json.dumps(data,indent=1))
    with (dest/'coverage.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['edge','start_m','end_m','distinct_frames','observed'])
        for e in data['edges']:
            step=e['length']/len(e['hits'])
            for j,n in enumerate(e['hits']):w.writerow([e['id'],j*step,(j+1)*step,n,int(n>=3)])
    print(data['run'],data['frames'],data['groups'])

if __name__=='__main__':save(Path(sys.argv[1]),Path(sys.argv[2]))
