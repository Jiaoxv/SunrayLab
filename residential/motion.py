"""Run in Blender 3.6 with Residential.blend already open. Use post-flight records only."""
from pathlib import Path
import os,sys,json,math,xml.etree.ElementTree as E
import numpy as np
import bpy as b
from mathutils import Vector,Quaternion
folder=Path(sys.argv[sys.argv.index('--')+1]).resolve()
models=Path.home()/'sunray-lab/Sunray/Simulation/sunray_simulator/models'
b.context.preferences.filepaths.save_version=0
s=b.context.scene
data=np.loadtxt(folder/'reference.csv',delimiter=',',skiprows=1)
events=json.loads((folder/'events.json').read_text())
t0=data[0,0];fps=24
frame=lambda t:1+round((t-t0)*fps)
s.render.fps=fps;s.frame_start=1;s.frame_end=frame(data[-1,0])
s.render.resolution_x=1600;s.render.resolution_y=960;s.cycles.samples=10
coll=b.data.collections.new('SITL  |  '+folder.name)
s.collection.children.link(coll)
def move(o):
    for c in list(o.users_collection):c.objects.unlink(o)
    coll.objects.link(o)
def mat(name,c,metal=.1,emission=0):
    m=b.data.materials.new(name);m.use_nodes=True;m.diffuse_color=(*c,1)
    n=m.node_tree.nodes.get('Principled BSDF')
    n.inputs['Base Color'].default_value=(*c,1);n.inputs['Metallic'].default_value=metal
    n.inputs['Emission'].default_value=(*c,1);n.inputs['Emission Strength'].default_value=emission
    return m
body=mat('Graphite',(.028,.047,.066),.4)
orange=mat('Marking',(.98,.105,.035))
blue=mat('Front',(.024,.23,.8))
teal=mat('Flight log',(.004,.43,.37),.12,.4)
light=mat('Optics',(.62,.73,.8),.25)
b.ops.object.empty_add(type='PLAIN_AXES')
drone=b.context.object;drone.name='Sunray-150 | model_states ENU';move(drone)
drone.rotation_mode='QUATERNION'
def stl(file,name,xyz,rpy,material):
    b.ops.import_mesh.stl(filepath=str(models/'drone_models'/file))
    obj=b.context.object;obj.name=name;move(obj);obj.parent=drone
    obj.location=xyz;obj.rotation_euler=rpy;obj.scale=(.03,)*3
    obj.data.materials.append(material)
    if len(obj.data.polygons)>50000:
        m=obj.modifiers.new('Viewport reduction','DECIMATE');m.ratio=.13
        b.ops.object.modifier_apply(modifier=m.name)
    return obj
stl('sunray150_with_mid360/meshes/sunray.stl','Sunray 150',(0,0,.0525),(0,0,-1.57),body)
vehicle=E.parse(folder/'sunray.world').find(".//model[@name='uav1']")
for i in range(4):
    p=list(map(float,vehicle.find("link[@name='rotor_%s']/pose"%i).text.split()))
    stl('sunray150/meshes/sunray_cw.stl','Rotor '+str(i),p[:3],(1.57,0,0),orange if i in (0,2) else blue)
# Annotate the virtual sensors. These visual proxies do not enter Gazebo.
def marker(pos,scale,material,kind):
    if kind=='camera':b.ops.mesh.primitive_cube_add(size=1)
    else:b.ops.mesh.primitive_cylinder_add(vertices=32,radius=.5,depth=1)
    o=b.context.object;move(o);o.name=kind;o.parent=drone;o.location=pos;o.scale=scale;o.data.materials.append(material)
marker((.036,-.0155,.152),(.068,.068,.049),light,'LiDAR housing')
marker((.036,-.0155,.177),(.063,.063,.025),body,'LiDAR optical')
marker((.122,0,.06),(.018,.084,.02),blue,'camera')
times=np.arange(0,len(data),2)
for i in np.r_[times,len(data)-1]:
    row=data[i];drone.location=row[1:4];drone.rotation_quaternion=Quaternion((row[7],*row[4:7]))
    for p in ('location','rotation_quaternion'):drone.keyframe_insert(data_path=p,frame=frame(row[0]))
for curve in drone.animation_data.action.fcurves:
    for k in curve.keyframe_points:k.interpolation='LINEAR'
for e in events:
    s.timeline_markers.new(e[1]+(' / '+e[2] if isinstance(e[2],str) else ''),frame=frame(e[0]))
    if e[1]=='inserted':
        b.ops.mesh.primitive_cylinder_add(vertices=48,radius=.20,depth=4.4,location=(*e[2:4],2.2))
        o=b.context.object;move(o);o.name='Transient work post';o.data.materials.append(orange)
        for t,h in [(frame(e[0])-1,True),(frame(e[0]),False)]:
            o.hide_render=o.hide_viewport=h
            o.keyframe_insert(data_path='hide_render',frame=t);o.keyframe_insert(data_path='hide_viewport',frame=t)
# A reveal curve parameterised by cumulative distance, following actual timestamps.
path=b.data.curves.new('Flight record','CURVE');path.dimensions='3D';path.bevel_depth=.015;path.bevel_resolution=3
line=path.splines.new('POLY')
points=data[::4];line.points.add(len(points)-1)
for k,a in zip(line.points,points):k.co=(*a[1:4],1)
path.materials.append(teal)
o=b.data.objects.new('Observed flight path',path);coll.objects.link(o)
path.bevel_factor_mapping_end='SPLINE'
distance=np.r_[0.,np.linalg.norm(np.diff(points[:,1:4],axis=0),axis=1).cumsum()]
for i in range(len(points)):
    path.bevel_factor_end=distance[i]/distance[-1]
    path.keyframe_insert(data_path='bevel_factor_end',frame=frame(points[i,0]))
for k in path.animation_data.action.fcurves[0].keyframe_points:k.interpolation='LINEAR'
def cam(name,point,at,lens):
    b.ops.object.camera_add(location=point)
    o=b.context.object;move(o);o.name=name;o.data.lens=lens;o.rotation_euler=(Vector(at)-o.location).to_track_quat('-Z','Y').to_euler()
    return o
wide=cam('West wall | overview',(-17.6,2.2,9),(-1.4,0,3.35),32)
camera=cam('West wall | follow',(-10,-3,5.7),(-2,-4,2.4),38)
s.camera=camera
# Smooth dolly along the wall. The vehicle itself is driven directly by telemetry.
filtered=np.convolve(np.pad(data[:,2],(90,90),mode='edge'),np.ones(181)/181,mode='valid')
for i in range(0,len(data),12):
    camera.location.y=float(filtered[i]+2.25)
    camera.rotation_euler=(Vector((-2.1,float(filtered[i]),2.42))-camera.location).to_track_quat('-Z','Y').to_euler()
    camera.keyframe_insert(data_path='location',frame=frame(data[i,0]))
    camera.keyframe_insert(data_path='rotation_euler',frame=frame(data[i,0]))
s.frame_set(frame(56))
s.render.filepath='//WestFlight.png'
for area in b.context.screen.areas:
    if area.type=='VIEW_3D':
        area.spaces.active.overlay.show_overlays=False
        area.spaces.active.region_3d.view_perspective='CAMERA'
        area.spaces.active.shading.color_type='MATERIAL'
b.data.texts.new('SOURCES.txt').write('OSRF CitySim, Apache 2.0; gazebo_models, Nathan Koenig et al., CC BY 3.0. Sunray Simulation meshes adapted locally for inspection. Flight log: '+folder.name+'. Colors, sensor markers, trajectory and pipeline added. See NOTICE.md.')
b.ops.wm.save_as_mainfile(filepath=str(Path.cwd()/'WallFlight.blend'),compress=True)
b.ops.render.render(write_still=True)


