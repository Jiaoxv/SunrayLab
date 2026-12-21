"""Change only the disposable fleet workspace."""
from scene import *
assert Path.cwd().parent==Path.home()/'sunray-lab' and Path.cwd().name.startswith('fleet-')
config=ROOT/'config/scene.json'
points=[[.5,0],[1.7,0],[2.7,0]]+[[2.7+1.25*np.sin(q),1.25*(1-np.cos(q))] for q in np.linspace(0,np.pi/2,4)[1:]]
branch=[[1.7,0],[1.7,1.3]]
c=dict(read(config),pipe=points,branch=branch,obstacle_count=1,lateral=-.85,source_arcs=[],strength=[])
dump(config,c);dump('variant.json',c)
s=Scene(c)
tree=ET.parse('scanned.world');w=tree.find('world')
for m in w.findall('model'):
    if m.get('name').startswith(('obstacle_','pipe_line')):w.remove(m)
for name,path in [('pipe_line',points),('branch',branch)]:
    w.append(ET.fromstring(world.build_model_sdf(name,path,.033,True)).find('model'))
w.append(ET.fromstring(s.ox.strip()))
tree.write('scanned.world')

