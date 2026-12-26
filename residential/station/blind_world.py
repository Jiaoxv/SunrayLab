"""Build only the isolated Gazebo fixture. Geometry stays out of the mission process."""
from pathlib import Path
import math,json,random,sys
from xml.etree import ElementTree as ET

def build(asset,seed,out):
    rng=random.Random(seed)
    lo,hi=json.loads(Path('house_sizes.json').read_text())[asset]
    span=[b-a for a,b in zip(lo,hi)]
    margin=rng.uniform(.45,.72)
    x,y=[v/2+margin for v in span[:2]]
    base=ET.parse('sunray.world')
    w=base.find('world')
    for obj in list(w):
        if obj.tag=='include' or (obj.tag=='model' and obj.get('name') not in ('local_flat_ground','uav1')):w.remove(obj)
    def add(el,k,v):
        o=ET.SubElement(el,k)
        o.text=v if isinstance(v,str) else ' '.join(map(str,v))
        return o
    house=ET.SubElement(w,'model',name='residence')
    add(house,'static','true')
    shell=ET.SubElement(house,'link',name='building')
    for tag in ('visual','collision'):
        part=ET.SubElement(shell,tag,name='residential_mesh')
        mesh=ET.SubElement(ET.SubElement(part,'geometry'),'mesh')
        add(mesh,'uri',(Path.cwd()/(asset+'.stl')).as_uri())
        if tag=='visual':
            mat=ET.SubElement(part,'material')
            for prop in ('ambient','diffuse'):add(mat,prop,[.61,.71,.78,1])

    add(house,'pose',[-(a+b)/2 for a,b in zip(lo[:2],hi[:2])]+[-lo[2],0,0,0])
    m=ET.SubElement(w,'model',name='experiment')
    add(m,'static','true')
    link=ET.SubElement(m,'link',name='network')
    edges=[]
    def pipe(name,a,b,r=.072,fixture=False):
        dx,dy,dz=[v-u for u,v in zip(a,b)]
        length=math.sqrt(dx**2+dy**2+dz**2)
        pose=[(u+v)/2 for u,v in zip(a,b)]+[0,math.atan2(math.hypot(dx,dy),dz),math.atan2(dy,dx)]
        for tag in ('visual','collision'):
            obj=ET.SubElement(link,tag,name=name)
            add(obj,'pose',pose)
            cyl=ET.SubElement(ET.SubElement(obj,'geometry'),'cylinder')
            add(cyl,'radius',[r]);add(cyl,'length',[length])
            if tag=='visual':
                mat=ET.SubElement(obj,'material')
                for key in ('ambient','diffuse'):add(mat,key,[.19,.29,.4,1] if fixture else [1,.51,.015,1])
        if not fixture:edges.append(dict(id=name,a=a,b=b,length=length,radius=r))
    z=rng.uniform(2.12,2.75)
    corners=[[-x,-y,z],[-x,y,z],[x,y,z],[x,-y,z]]
    for i,(a,b) in enumerate(zip(corners,corners[1:]+corners[:1])):
        pipe('main'+str(i),a,b)
        n=rng.randint(2,4)
        for k in range(n):
            u=(k+rng.uniform(.25,.75))/n
            q=[a[j]+u*(b[j]-a[j]) for j in range(3)]
            pipe('rise%d_%d'%(i,k),q,[*q[:2],z+rng.uniform(1.25,2.35)],.053)
    # Seeded side, stand-off and tangential offset. Body yaw starts along world +X.
    side=seed%4
    a,b=corners[side],corners[(side+1)%4]
    u=rng.uniform(.30,.70)
    nx,ny=[(-1,0),(0,1),(1,0),(0,-1)][side]
    standoff=rng.uniform(2.65,3.3)
    pad=[a[0]*(1-u)+b[0]*u+nx*standoff,a[1]*(1-u)+b[1]*u+ny*standoff,0]
    pole=[rng.uniform(-.2,.2)*x,-y-rng.uniform(3.28,3.55)]
    pipe('post',[*pole,0],[*pole,4.4],.125,True)
    # Street furniture outside the flight band, shared by all cases.
    for j in range(2):
        for k in (-1,1):
            for idx in range(-3,4):
                pos=[k*((x,y)[j]+7.3),idx*3.5+rng.uniform(-.65,.65)]
                if j:pos=pos[::-1]
                pipe('street%d_%d_%d'%(j,k,idx),[*pos,0],[*pos,5.5],.23,True)
    w.find("model[@name='uav1']/pose").text='0 0 .18 0 0 0'
    for obj in w:
        if obj.tag not in ('model','include') or obj.get('name')=='uav1':continue
        pose=obj.find('pose')
        if pose is None:pose=add(obj,'pose',[0]*6)
        values=list(map(float,pose.text.split()))
        pose.text=' '.join(map(str,[values[j]-pad[j] for j in range(3)]+values[3:]))
    base.write('sunray.world')
    (out/'pad.json').write_text(json.dumps(dict(side='loop',origin=pad,yaw=0)))
    (out/'fixture.json').write_text(json.dumps(dict(mesh='baked',asset=asset,seed=seed,edges=edges,pad=pad,pole=pole),indent=1))
if __name__=='__main__':build(sys.argv[1],int(sys.argv[2]),Path(sys.argv[3]))
