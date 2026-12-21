"""CitySim apartment_140. The inspection frame points +X towards its west wall."""
from pathlib import Path
import math,os,json,copy,xml.etree.ElementTree as E
import numpy as np
root=Path(os.getenv('MAP',Path(__file__).resolve().parent/'assets'))
source=E.parse(root/'citysim-master/worlds/simple_city.world')
world=E.Element('sdf',version='1.6')
w=E.SubElement(world,'world',name='default')
def add(parent,tag,value):
    node=E.SubElement(parent,tag)
    node.text=value if isinstance(value,str) else ' '.join('%.9g'%v for v in value)
    return node
def model(name):
    m=E.SubElement(w,'model',name=name)
    add(m,'static','true')
    return E.SubElement(m,'link',name='base')
def part(link,name,kind,size,position,color,collision=True):
    for tag in (['collision','visual'] if collision else ['visual']):
        p=E.SubElement(link,tag,name=name)
        add(p,'pose',position)
        shape=E.SubElement(E.SubElement(p,'geometry'),kind)
        if kind=='box':add(shape,'size',size)
        else:
            add(shape,'radius',size[:1])
            if kind=='cylinder':add(shape,'length',size[1:])
        if tag=='visual':
            mat=E.SubElement(p,'material')
            for k in ['ambient','diffuse']:add(mat,k,[*color,1])
w.append(E.fromstring('<physics type="ode"><max_step_size>0.004</max_step_size><real_time_update_rate>250</real_time_update_rate></physics>'))
light=E.SubElement(w,'light',name='sun',type='directional')
add(light,'pose',[0,0,30,0,0,0]);add(light,'diffuse',[.92,.92,.92,1]);add(light,'direction',[.5,.25,-1])
pave=model('local_flat_ground')
part(pave,'grade','box',[100,100,.2],[10,0,-.1,0,0,0],[.43,.46,.45])
T=1.57-math.pi/2
R=np.array([[math.cos(T),-math.sin(T)],[math.sin(T),math.cos(T)]])
placements=[]
for inc in source.iter('include'):
    name=inc.findtext('name','')
    if name not in ['apartment_140','oak_tree_141','oak_tree_142','oak_tree_143','oak_tree_144','lamp_post_508','telephone_pole_532','telephone_pole_533','fire_hydrant_145','house_3_132','house_2_135']:continue
    obj=copy.deepcopy(inc)
    a=np.fromstring(obj.findtext('pose'),sep=' ')
    a[:2]=R@(a[:2]-[87.36,-21.48])+[10.74,0]
    a[2]-=5.01;a[5]+=T
    obj.find('pose').text=' '.join(map(str,a))
    placements.append([name,obj.findtext('uri')[8:],a.tolist()])
    w.append(obj)
net=model('residential_gas_demo')
yellow=[1,.51,.015];grey=[.15,.18,.21];red=[.85,.04,.015]
edges=[]
def tube(name,a,b,r=.052,color=yellow,log=True):
    a=np.array(a);b=np.array(b);x,y,z=b-a
    l=float(np.linalg.norm(b-a))
    part(net,name,'cylinder',[r,l],[*((a+b)/2),0,math.atan2(math.hypot(x,y),z),math.atan2(y,x)],color)
    if log:edges.append(dict(id=name,a=a.tolist(),b=b.tolist(),radius=r,length=l))
def valve(name,x,y,z):
    tube(name+'body',[x,y,z-.09],[x,y,z+.09],.092,grey,False)
    part(net,name+'handle','box',[.085,.29,.042],[x+(-.12 if x<5 else .12),y,z,0,0,0],red)
stations=[-6.3,-3.4,-2,2,3.4,6.3]
for label,x,wall in [('W',-.63,0),('E',22.11,21.48)]:
    chain=[-7.4,*stations,7.4]
    for i,(a,b) in enumerate(zip(chain,chain[1:])):
        tube(label+'Header'+str(i),[x,a,2.5],[x,b,2.5],.073)
    for i,y in enumerate(stations):
        name=label+str(i)
        for j,(z,h) in enumerate(zip([2.5,4.55,7.7],[4.55,7.7,8.55])):
            tube(name+'Rise'+str(j),[x,y,z],[x,y,h])
            tube(name+'Tap'+str(j),[x,y,h],[wall,y,h],.035)
            # The DAE wall is 3.53 mm behind the nominal datum. Terminate
            # the stub in a 40 mm sleeve through that plane, not in mid-air.
            tube(name+'Sleeve'+str(j),[wall-.02,y,h],[wall+.02,y,h],.069,grey,False)
        valve(name,x,y,3)
        for j,h in enumerate([2.5,4.55,7.7,8.55]):
            part(net,name+'T'+str(j),'sphere',[.092 if not j else .065],[x,y,h,0,0,0],yellow)
        for j,h in enumerate([3.5,6.,8.1]):
            part(net,name+'clip'+str(j),'box',[.65,.052,.05],[(wall+x)/2,y,h,0,0,0],grey)
            tube(name+'ring'+str(j),[x,y,h-.036],[x,y,h+.036],.064,grey,False)
route=[[-.63,7.4,2.5],[-.63,10.65,2.5],[22.11,10.65,2.5],[22.11,7.4,2.5]]
for i,(a,b) in enumerate(zip(route,route[1:])):
    tube('north'+str(i),a,b,.073)
    part(net,'corner'+str(i),'sphere',[.083],[*b,0,0,0],yellow)
for i,x in enumerate([-.63,22.11]):
    tube('Feed'+str(i),[x,-7.4,0],[x,-7.4,2.5],.073)
    valve('Root'+str(i),x,-7.4,1.1)
for i,x in enumerate([.5,3.5,7.,10.75,14.5,18.,21.]):
    tube('rack'+str(i),[x,10.65,0],[x,10.65,2.43],.045,grey,False)
    part(net,'shoe'+str(i),'box',[.28,.28,.12],[x,10.65,.06,0,0,0],grey)
E.ElementTree(world).write('residential.world')
Path('layout.json').write_text(json.dumps(dict(origin=[87.36,-21.48,5.01],yaw=T,placements=placements,edges=edges,stations=stations),indent=2))
print(len(edges),sum(e['length'] for e in edges))


