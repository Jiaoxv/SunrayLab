"""Blender background check. Compare the saved meshes with Gazebo SDF and centerline graph."""
import bpy as b, json,xml.etree.ElementTree as E
from mathutils import Vector
from mathutils.bvhtree import BVHTree
from pathlib import Path
from collections import defaultdict
def tree(o):
    return BVHTree.FromPolygons([o.matrix_world@v.co for v in o.data.vertices],[p.vertices[:] for p in o.data.polygons])
layout=json.loads(Path('layout.json').read_text())
world=E.parse('residential.world')
mesh=b.data.objects['Apartment']
tree_house=tree(mesh)
bounds=[mesh.matrix_world@Vector(a) for a in mesh.bound_box]
assert abs(max(a.z for a in bounds)-14.79327)<.01
mat_errors=[]
for o in b.data.objects:
    if o.type!='MESH':continue
    for m in o.data.materials:
        if not m or not m.use_nodes:continue
        for n in m.node_tree.nodes:
            if n.type=='TEX_IMAGE' and (not n.image or not n.image.packed_file):mat_errors.append(o.name)
assert not mat_errors,mat_errors
touch=[];graph=defaultdict(set)
for e in layout['edges']:
    name=e['id'];obj=b.data.objects[name]
    a=Vector(e['a']);z=Vector(e['b'])
    assert abs((a-z).length-e['length'])<1e-5
    endpoints=[obj.matrix_world@Vector((0,0,sign*e['length']/2)) for sign in (-1,1)]
    assert max(min((v-t).length for v in endpoints) for t in [a,z])<.0001,name
    assert world.find(".//collision[@name='%s']"%name) is not None
    if tree_house.overlap(tree(obj)):touch.append(name)
    graph[tuple(a)].add(tuple(z));graph[tuple(z)].add(tuple(a))
connected=set()
todo=[next(iter(graph))]
while todo:
    n=todo.pop()
    if n in connected:continue
    connected.add(n);todo.extend(graph[n]-connected)
assert len(connected)==len(graph)
assert len(layout['edges'])==91
assert all('Tap' in n for n in touch),touch
if 'W0Sleeve0' in b.data.objects:
    for name in [q['id'].replace('Tap','Sleeve') for q in layout['edges'] if 'Tap' in q['id']]:
        assert tree_house.overlap(tree(b.data.objects[name])),name
        assert tree(b.data.objects[name]).overlap(tree(b.data.objects[name.replace('Sleeve','Tap')])),name
result=dict(wall_sleeves=sum('Sleeve' in o.name for o in b.data.objects),file=Path(b.data.filepath).name,connected_nodes=len(graph),edges=len(layout['edges']),centerline_m=sum(e['length'] for e in layout['edges']),
        apartment_height_m=max(a.z for a in bounds),mesh_intersections=touch,unpacked_textures=mat_errors)
if 'Sunray-150 | model_states ENU' in b.data.objects:
    s=b.context.scene
    vehicle=b.data.objects['Sunray-150 | model_states ENU']
    points=[]
    for frame in [1,900,s.frame_end]:
        s.frame_set(frame);points.append(list(vehicle.location))
    assert (Vector(points[1])-Vector(points[0])).length>2.5
    line=b.data.objects['Observed flight path']
    differences=[]
    for fr in range(420,s.frame_end,91):
        s.frame_set(fr)
        ev=line.evaluated_get(b.context.evaluated_depsgraph_get())
        trace=ev.to_mesh()
        tip=sum((v.co for v in trace.vertices[-12:]),Vector())/12
        differences.append((vehicle.location-tip).length)
        ev.to_mesh_clear()
    result['sampled_max_trail_error_m']=max(differences)
    assert max(differences)<.08,max(differences)
    result.update(frames=s.frame_end,positions=points,fps=s.render.fps)
Path(Path(b.data.filepath).stem+'-check.json').write_text(json.dumps(result,indent=2))
print('BLEND_OK',result)


