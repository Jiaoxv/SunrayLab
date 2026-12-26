"""Incrementally reconstruct from immutable RGB-D + lidar + pose packets.
Axis convention is local XYZ (up = Z) in metres. No simulator inputs.
"""
import sys,base64,struct,json
from pathlib import Path
sys.path.append('/usr/lib/python3/dist-packages')
import numpy as np
import cv2
from scipy.spatial.transform import Rotation
from slam import pixels,EXTRINSIC

def ids(q,side):
    v=np.floor(q/side+.5).astype(np.int64)
    return (v[:,0]*32768+v[:,1])*32768+v[:,2]

def jpeg(a):
    return base64.b64encode(cv2.imencode('.jpg',a,[cv2.IMWRITE_JPEG_QUALITY,83])[1]).decode()

def grid_indices(h,w):
    i=np.arange(w*h).reshape(h,w)[:-1,:-1].ravel()
    return np.vstack([np.c_[i,i+w,i+1],np.c_[i+1,i+w,i+w+1]])

def pack(meta,b=b''):
    js=json.dumps(meta,ensure_ascii=False,allow_nan=False,separators=(',',':')).encode()
    js+=b' '*(-len(js)%4)
    return struct.pack('<I',len(js))+js+b

class Incremental:
    def __init__(self):
        self.seen={};self.tiles=set();self.simplices=set()
        self.positions=[];self.colors=[];self.faces=[];self.history=[]
        self.grid=None;self.length=0;self.previous=None
    def integrate(self,path,transform=None):
        with np.load(path,allow_pickle=False) as f:
            p=f['p'];R=Rotation.from_quat(f['rotation']);t=float(f['t'])
            lag=float(f['td'])-t;speed=f['velocity']
            if transform is not None:
                rot,shift,delta,side=transform
                p=rot.apply(p)+shift;R=rot*R;t+=delta;speed=rot.apply(speed)
            depth=f['depth'];rgb=f['rgb'];scan=f['scan'];wall=float(f['wall'])
            meta=dict(t=t,p=p.round(4).tolist(),q=R.as_quat().round(6).tolist(),
                    matches=int(f['matches']),dt=round(1000*abs(lag)),revisits=int(f['revisit']),
                    lidar=len(scan),wall=wall,velocity=speed.round(4).tolist(),leg=side if transform is not None else 'local')
        # Read-only VLA estimates in the original local coordinate system.
        if transform is None and Path(__file__).with_name('vla_weights.npz').is_file():
            from vla_policy import COMMANDS,encode,predict
            u=encode(rgb,depth,speed,R.as_quat())
            if u is not None:
                meta['vla']=dict(zip(COMMANDS,predict(u).astype(float).round(5).tolist()))
        if self.history and t<=self.history[-1]['t']:raise ValueError('out-of-order sensor frame')
        if self.grid is None:
            self.grid=pixels(*depth.shape);self.tri=grid_indices(*depth.shape)
        good=np.isfinite(depth)&(depth>.25)&(depth<9)
        if depth.shape!=self.grid.shape[:2] or not np.isfinite(p).all():raise ValueError('packet geometry')
        z=np.where(good,depth,0)
        if not len(rgb):
            rgb=cv2.applyColorMap(np.uint8(np.clip(z*34,0,255)),cv2.COLORMAP_VIRIDIS)[:,:,::-1]
            meta['color']='depth'
        else:meta['color']='rgb'
        meta.update(rgb=jpeg(rgb[:,:,::-1]),depth=jpeg(cv2.applyColorMap(np.uint8(np.clip(z*44,0,255)),cv2.COLORMAP_TURBO)),
                    valid=int(good.sum()))
        if self.previous is not None:self.length+=np.linalg.norm(p-self.previous)
        self.previous=p
        # Translate the optical sensor to its acquisition time with local velocity.
        optical=R.apply(self.grid[good]*depth[good,None]+EXTRINSIC)+p+np.clip(meta['velocity'],-1,1)*lag
        laser=R.apply(scan)+p
        laser=laser[(laser[:,2]>-.06)&(np.linalg.norm(laser-p,axis=1)<10)]
        points=np.vstack([optical,laser])
        colors=np.vstack([rgb[good],np.tile([65,192,225],(len(laser),1))]).astype('u1')
        # Preserve the sensor of origin in the fourth byte.
        src=np.arange(len(points))>=len(optical)
        keys=ids(points,.036)
        keys[src]=ids(laser,.083)*2+1
        keys[~src]*=2
        unique,first,inverse=np.unique(keys,return_index=True,return_inverse=True)
        start=len(self.seen)
        indices=np.fromiter((self.seen.setdefault(k,len(self.seen)) for k in unique.tolist()),np.int64,count=len(unique))
        fresh=first[indices>=start]
        xyz=np.ascontiguousarray(points[fresh],dtype='<f4')
        rgba=np.ascontiguousarray(np.c_[colors[fresh],src[fresh]],dtype='u1')
        self.positions.append(xyz);self.colors.append(rgba)
        # Triangulate measured neighbours only. Never connect across a hole or depth edge.
        remap=np.full(good.shape,-1,dtype=np.int64)
        remap[good]=np.arange(len(optical))
        ij=remap.ravel()[self.tri]
        ij=ij[np.min(ij,axis=1)>=0]
        ij=ij[np.ptp(depth[good][ij],axis=1)<.085]
        mapped=indices[inverse[:len(optical)]][ij]
        ok=(mapped[:,0]!=mapped[:,1])&(mapped[:,1]!=mapped[:,2])&(mapped[:,2]!=mapped[:,0])
        # Limit repeated surfaces from adjacent scans using sub-voxel centroid bins.
        ij=ij[ok];mapped=mapped[ok]
        cells=ids(optical[ij].mean(axis=1),.022)
        new=np.fromiter((k not in self.tiles and self.tiles.add(k) is None for k in cells.tolist()),bool,count=len(cells))
        cand=mapped[new]
        # Different projected centroids can still weld to the same triangle.
        # Canonical vertex order removes duplicates independent of winding.
        ids3=np.sort(cand,axis=1)
        def unseen_triangle(a,b,c):
            key=(a<<64)|(b<<32)|c
            if key in self.simplices:return False
            self.simplices.add(key)
            return True
        keep=np.fromiter((unseen_triangle(*row) for row in ids3.tolist()),bool,count=len(ids3))
        triangles=np.ascontiguousarray(cand[keep],dtype='<u4')
        self.faces.append(triangles)
        meta.update(i=len(self.history),count=len(self.seen),dist=round(self.length,2),
                    n=len(xyz),nf=len(triangles),faces=len(self.simplices))
        self.history.append(meta)
        return pack(meta,xyz.tobytes()+rgba.tobytes()+triangles.tobytes())
    def export(self,directory):
        directory=Path(directory);directory.mkdir(parents=True,exist_ok=True)
        xyz=np.vstack(self.positions);rgba=np.vstack(self.colors);tri=np.vstack(self.faces)
        pc=np.empty(len(xyz),dtype=[('xyz','<f4',3),('rgb','u1',3),('sensor','u1')])
        pc['xyz']=xyz;pc['rgb']=rgba[:,:3];pc['sensor']=rgba[:,3]
        header=('ply\nformat binary_little_endian 1.0\ncomment Z up, metres; sensor 0 RGBD, 1 lidar\nelement vertex %d\n'
                'property float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\n'
                'property uchar blue\nproperty uchar sensor\nend_header\n')%len(xyz)
        (directory/'Survey.ply').write_bytes(header.encode()+pc.tobytes())
        if len(tri):
            used,inv=np.unique(tri.ravel(),return_inverse=True)
            write_glb(directory/'Survey.glb',xyz[used],rgba[used,:3],inv.astype('<u4'))
        (directory/'trajectory.json').write_text(json.dumps([{k:v for k,v in row.items() if k not in ('rgb','depth')}
            for row in self.history],indent=1))

def write_glb(path,xyz,rgb,indices):
    # glTF is Y up. Vertex colors in glTF are linear.
    vertices=np.ascontiguousarray(xyz[:,[0,2,1]]*[1,1,-1],dtype='<f4')
    c=rgb/255.
    color=np.ascontiguousarray(np.where(c<=.04045,c/12.92,((c+.055)/1.055)**2.4),dtype='<f4')
    binary=vertices.tobytes()+color.tobytes()+indices.tobytes()
    n=vertices.nbytes
    doc=dict(asset=dict(version='2.0',generator='Sunray survey station'),scene=0,
        scenes=[dict(nodes=[0])],nodes=[dict(mesh=0,name='RGB-D survey, metres')],
        meshes=[dict(primitives=[dict(attributes=dict(POSITION=0,COLOR_0=1),indices=2,material=0)])],
        materials=[dict(doubleSided=True,pbrMetallicRoughness=dict(metallicFactor=0,roughnessFactor=1))],
        buffers=[dict(byteLength=len(binary))],
        bufferViews=[dict(buffer=0,byteOffset=o,byteLength=l,target=target) for o,l,target in [(0,n,34962),(n,n,34962),(2*n,indices.nbytes,34963)]],
        accessors=[dict(bufferView=0,componentType=5126,type='VEC3',count=len(vertices),
                    min=vertices.min(axis=0).tolist(),max=vertices.max(axis=0).tolist()),
                    dict(bufferView=1,componentType=5126,type='VEC3',count=len(vertices)),
                    dict(bufferView=2,componentType=5125,type='SCALAR',count=len(indices))])
    data=json.dumps(doc,separators=(',',':')).encode()
    data+=b' '*(-len(data)%4)
    path.write_bytes(struct.pack('<4sIII4s',b'glTF',2,28+len(data)+len(binary),len(data),b'JSON')+data+
                    struct.pack('<I4s',len(binary),b'BIN\0')+binary)
