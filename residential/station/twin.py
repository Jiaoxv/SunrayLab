"""Blender 3.6. Import the measured mesh, overlay fitted features and replay the flights."""
import sys,json,math
from pathlib import Path
import bpy
from mathutils import Vector,Quaternion
args=sys.argv[sys.argv.index('--')+1:]
folder=Path(args[0]).resolve()
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.context.preferences.filepaths.save_version=0
scene=bpy.context.scene
data=json.loads((folder/'observations.json').read_text())
frames=json.loads((folder/'trajectory.json').read_text())
bpy.ops.import_scene.gltf(filepath=str(folder/'Survey.glb'))
meshes=[o for o in scene.objects if o.type=='MESH']
print('RECEIVED',[(o.name,len(o.data.vertices),len(o.data.polygons)) for o in meshes],frames[-1]['faces'],flush=True)
assert meshes and sum(len(o.data.polygons) for o in meshes)==frames[-1]['faces']
for o in meshes:
    o.name='Measured RGB-D surface'
    assert o.data.color_attributes
    m=bpy.data.materials.new('Survey vertex colors')
    m.use_nodes=True;nodes=m.node_tree.nodes;nodes.clear()
    attr=nodes.new('ShaderNodeVertexColor');attr.layer_name=o.data.color_attributes[0].name
    light=nodes.new('ShaderNodeEmission');out=nodes.new('ShaderNodeOutputMaterial')
    m.node_tree.links.new(attr.outputs[0],light.inputs[0]);m.node_tree.links.new(light.outputs[0],out.inputs[0])
    o.data.materials.clear();o.data.materials.append(m)
def material(name,c):
    m=bpy.data.materials.new(name);m.use_nodes=True;m.diffuse_color=(*c,1)
    bsdf=m.node_tree.nodes.get('Principled BSDF');bsdf.inputs['Base Color'].default_value=m.diffuse_color
    bsdf.inputs['Emission'].default_value=m.diffuse_color;bsdf.inputs['Emission Strength'].default_value=.85
    return m
line=material('Measured cylinders',(1,.44,.032))
red=material('Synthetic source estimates',(1,.046,.04))
green=material('Estimated trajectory',(.04,.95,.77))
def layer(name):
    group=bpy.data.collections.new(name);scene.collection.children.link(group);return group
pipes=layer('PCL | cylinder candidates')
markers=layer('Synthetic gas | estimated only')
trajectory=layer('SLAM | separate sorties')
def move(obj,group,mat):
    for c in list(obj.users_collection):c.objects.unlink(obj)
    group.objects.link(obj);obj.data.materials.append(mat)
def ball(p,r,name,group,mat):
    bpy.ops.mesh.primitive_uv_sphere_add(segments=20,ring_count=10,radius=r,location=p)
    o=bpy.context.object;o.name=name;move(o,group,mat);return o
for i,g in enumerate(data['segments']):
    a=Vector(g['a']);b=Vector(g['b'])
    bpy.ops.mesh.primitive_cylinder_add(vertices=20,radius=g['r']+.012,depth=(b-a).length,location=(a+b)*.5)
    o=bpy.context.object;o.name='Cylinder %02d'%i;o.rotation_euler=(b-a).to_track_quat('Z','Y').to_euler()
    if 'hits' in g:
        o['observations']=g['hits']
        if data['side']!='blind':o['fitted_radius_m']=g['r']
    else:o['estimated_link']=True
    move(o,pipes,line)
for g in data.get('gases',[data]):
    for p in g['points']:ball(p,.16,'Synthetic estimate',markers,red)
legs={}
for f in frames:legs.setdefault(f['leg'],[]).append(f)
scene.render.fps=24;scene.frame_start=1
def frame(t):return 1+round((t-frames[0]['t'])*6)
scene.frame_end=frame(frames[-1]['t'])
for name,track in legs.items():
    curve=bpy.data.curves.new(name,'CURVE');curve.dimensions='3D';curve.bevel_depth=.022;curve.bevel_resolution=2
    spline=curve.splines.new('POLY');spline.points.add(len(track)-1)
    for pt,row in zip(spline.points,track):pt.co=(*row['p'],1)
    o=bpy.data.objects.new('Track '+name,curve);trajectory.objects.link(o);curve.materials.append(green)
    body=ball((0,0,0),.18,'Survey pose '+name,trajectory,green)
    body.rotation_mode='QUATERNION'
    for x in (-.26,.26):
        for y in (-.26,.26):
            bpy.ops.mesh.primitive_torus_add(major_radius=.14,minor_radius=.025,major_segments=24,minor_segments=8)
            r=bpy.context.object;r.parent=body;r.location=(x,y,0);move(r,trajectory,green)
    for row in track:
        k=frame(row['t']);body.location=row['p'];q=row['q'];body.rotation_quaternion=Quaternion((q[3],*q[:3]))
        for prop in ['location','rotation_quaternion']:body.keyframe_insert(data_path=prop,frame=k)
    for k,v in [(frame(track[0]['t'])-1,0),(frame(track[0]['t']),1),(frame(track[-1]['t']),1),(frame(track[-1]['t'])+1,0)]:
        body.scale=(v,v,v);body.keyframe_insert(data_path='scale',frame=k)
    for c in body.animation_data.action.fcurves:
        for k in c.keyframe_points:k.interpolation='LINEAR'
    scene.timeline_markers.new(name,frame=frame(track[0]['t']))
scene.frame_set(frame(frames[len(frames)//5]['t']))
multi=data['side'] in ('loop','multi','adaptive')
target=Vector((10.7,2.6,4.) if multi else (2,6.5,4.3))
if data.get('automatic') or data['side'] in ('loop','adaptive','blind'):
    coords=[Vector(row['p']) for row in frames]
    target=Vector(tuple((min(q[i] for q in coords)+max(q[i] for q in coords))/2 for i in range(3)))
bpy.ops.object.camera_add(location=(-19,36,26) if multi else (-18,-.5,9))
cam=bpy.context.object
if data['side']=='blind':
    span=max(max(q[i] for q in coords)-min(q[i] for q in coords) for i in range(2))
    cam.location=target+Vector((-1.12,-1.72,1.48))*span
cam.rotation_euler=(target-cam.location).to_track_quat('-Z','Y').to_euler()
cam.data.lens=40 if multi else 41;scene.camera=cam
scene.view_settings.view_transform='Standard'
scene.world=bpy.data.worlds.new('Background');scene.world.color=(.009,.018,.035)
scene.render.engine='BLENDER_EEVEE';scene.eevee.taa_render_samples=8
scene.render.resolution_x=1440;scene.render.resolution_y=960;scene.render.resolution_percentage=100
for screen in bpy.data.screens:
    for a in screen.areas:
        if a.type=='VIEW_3D':
            a.spaces.active.region_3d.view_perspective='CAMERA'
            a.spaces.active.shading.color_type='VERTEX'
            a.spaces.active.overlay.show_overlays=False
bpy.ops.object.select_all(action='DESELECT')
file=folder/'DigitalTwin.blend'
bpy.ops.wm.save_as_mainfile(filepath=str(file),compress=True)
print('VALIDATED',frames[-1]['faces'],len(legs),len(data['segments']),file)
