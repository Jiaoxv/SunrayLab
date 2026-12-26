"""Optional registered reference layer. The measured GLB is left intact."""
import bpy,sys,json
from pathlib import Path
from mathutils import Vector
d=Path(sys.argv[-1]).resolve()
bpy.ops.wm.open_mainfile(filepath=str(d/'DigitalTwin.blend'))
scene=bpy.context.scene
data=json.loads((d/'observations.json').read_text())
corners=[Vector(e['a']) for e in data['segments'] if e['axis']!='z']
center=sum(corners,Vector())/len(corners)
asset=json.loads((d/'fixture.json').read_text())['asset']
root=Path.cwd().parent/'assets/gazebo_models-master'/asset
prior=bpy.data.collections.new('Reference only | textured residence & roof')
scene.collection.children.link(prior)
before=set(scene.objects)
bpy.ops.wm.collada_import(filepath=str(root/'meshes'/(asset+'.dae')),import_units=False)
bpy.context.view_layer.update()
new=set(scene.objects)-before
meshes=[o for o in new if o.type=='MESH']
xyz=[(o.matrix_world@v.co)*1.5 for o in meshes for v in o.data.vertices]
delta=Vector((center.x,center.y,0))-Vector([(min(p[i] for p in xyz)+max(p[i] for p in xyz))/2 if i<2 else min(p[i] for p in xyz) for i in range(3)])
img=bpy.data.images.load(str(next((root/'materials/textures').glob('*Diffuse.png'))))
img.pack()
m=bpy.data.materials.new('Original residential texture | reference')
m.use_nodes=True
tex=m.node_tree.nodes.new('ShaderNodeTexImage');tex.image=img
bs=m.node_tree.nodes.get('Principled BSDF')
m.node_tree.links.new(tex.outputs['Color'],bs.inputs['Base Color'])
m.node_tree.links.new(tex.outputs['Color'],bs.inputs['Emission']);bs.inputs['Emission Strength'].default_value=.6
for o in meshes:
    assert o.data.uv_layers
    mat=o.matrix_world.copy();o.parent=None;o.matrix_world=mat
    o.location=o.location*1.5+delta;o.scale*=1.5
    for c in list(o.users_collection):c.objects.unlink(o)
    prior.objects.link(o);o.data.materials.clear();o.data.materials.append(m)
    for face in o.data.polygons:face.material_index=0
    o['origin']='reference asset; not measured'
for o in new-set(meshes):bpy.data.objects.remove(o,do_unlink=True)
bpy.ops.object.select_all(action='DESELECT')
for o in scene.objects:
    if o.name.startswith('Measured RGB-D'):o.hide_set(True);o.hide_render=True
    elif o.type=='MESH' and (o in meshes or o.name.startswith(('Cylinder','Synthetic estimate'))):o.select_set(True)
for screen in bpy.data.screens:
    for area in screen.areas:
        if area.type=='VIEW_3D':area.spaces.active.shading.color_type='TEXTURE'
bpy.ops.export_scene.gltf(filepath=str(d/'Context.glb'),use_selection=True,export_format='GLB',export_animations=False)
bpy.ops.wm.save_as_mainfile(filepath=str(d/'Context.blend'),compress=True)
print('REFERENCE',asset,len(meshes),len(xyz))
