import bpy as b,os,math,json,xml.etree.ElementTree as E
from pathlib import Path
from mathutils import Vector, Matrix,Euler
b.ops.wm.read_factory_settings(use_empty=True)
b.context.preferences.filepaths.save_version=0
s=b.context.scene
root=Path(os.environ.get('MAP',Path(__file__).resolve().parent/'assets'))/'gazebo_models-master'
def group(name):
    c=b.data.collections.new(name);s.collection.children.link(c);return c
def move(o,g):
    for c in list(o.users_collection):c.objects.unlink(o)
    g.objects.link(o)
def mat(name,c,tex=None):
    if name in b.data.materials:return b.data.materials[name]
    m=b.data.materials.new(name);m.use_nodes=True;m.diffuse_color=(*c,1)
    nodes=m.node_tree.nodes;p=nodes.get('Principled BSDF')
    p.inputs['Base Color'].default_value=(*c,1)
    p.inputs['Roughness'].default_value=.62
    if tex:
        texnode=nodes.new('ShaderNodeTexImage');texnode.image=b.data.images.load(str(tex),check_existing=True)
        m.node_tree.links.new(texnode.outputs[0],p.inputs[0])
        if 'branch' in tex.name:
            m.node_tree.links.new(texnode.outputs[1],p.inputs['Alpha']);m.blend_method='CLIP'
    return m
for name,kind,pose in json.load(open('layout.json'))['placements']:
    folder=root/kind
    coll=group(name)
    scale=list(map(float,E.parse(folder/'model.sdf').findtext('.//visual/geometry/mesh/scale','1 1 1').split()))
    old=set(b.data.objects)
    b.ops.wm.collada_import(filepath=str(next((folder/'meshes').glob('*.dae'))),import_units=False)
    b.context.view_layer.update()
    mesh=[(o,o.matrix_world.copy()) for o in set(b.data.objects)-old if o.type=='MESH']
    for o,M in mesh:
        o.parent=None
        o.matrix_world=Matrix.Translation(pose[:3])@Euler(pose[3:]).to_matrix().to_4x4()@Matrix.Diagonal((*scale,1))@M
        move(o,coll)
        textures=list((folder/'materials/textures').glob('*'))
        options=[f for f in textures if 'diffuse' in f.name.lower()]
        if kind=='oak_tree':options=[p for p in options if ('branch' in p.name)==('branch' in o.name.lower() or 'leav' in o.name.lower())]
        o.data.materials.clear()
        o.data.materials.append(mat('CitySim '+kind+str(options[:1]),(.42,.44,.43),options[0] if options else None))
        print('IMPORT',name,o.name,list(o.dimensions),list(o.location),flush=True)
    for o in set(b.data.objects)-old:
        if o.type!='MESH':b.data.objects.remove(o,do_unlink=True)
net=group('GAS | residential test network')
for v in E.parse('residential.world').iter('visual'):
    pose=list(map(float,v.findtext('pose').split()));shape=v.find('geometry')[0]
    if shape.tag=='box':
        b.ops.mesh.primitive_cube_add(size=1);b.context.object.dimensions=list(map(float,shape.findtext('size').split()))
    if shape.tag=='cylinder':b.ops.mesh.primitive_cylinder_add(vertices=24,radius=float(shape.findtext('radius')),depth=float(shape.findtext('length')))
    if shape.tag=='sphere':b.ops.mesh.primitive_uv_sphere_add(segments=20,ring_count=12,radius=float(shape.findtext('radius')))
    o=b.context.object;o.name=v.get('name');o.location=pose[:3];o.rotation_euler=pose[3:]
    c=tuple(map(float,v.findtext('material/diffuse').split()[:3]))
    o.data.materials.append(mat('Utility '+str(c),c))
    move(o,net if o.name!='grade' else group('Local ground'))
for img in list(b.data.images):
    if not img.has_data and not Path(b.path.abspath(img.filepath)).exists():b.data.images.remove(img)
s.world=b.data.worlds.new('Daylight');s.world.use_nodes=True
s.world.node_tree.nodes.get('Background').inputs[0].default_value=(.69,.82,1,1)
s.world.node_tree.nodes.get('Background').inputs[1].default_value=.68
b.ops.object.light_add(type='SUN',location=(-8,-6,20))
sun=b.context.object;sun.data.energy=3;sun.data.angle=.12
sun.rotation_euler=Vector((.8,.45,-1)).to_track_quat('-Z','Y').to_euler()
def cam(name,pt,focus,lens):
    b.ops.object.camera_add(location=pt)
    o=b.context.object;o.name=name;o.data.lens=lens
    o.rotation_euler=(Vector(focus)-o.location).to_track_quat('-Z','Y').to_euler()
    return o
detail=cam('Inspection',(-6,-6,5.8),(-.5,-3.8,4.5),32)
s.camera=cam('District',(-26,17,14),(2,0,5.6),36)
s.render.engine='CYCLES';s.cycles.samples=6;s.cycles.use_denoising=True;s.cycles.max_bounces=3
s.view_settings.view_transform='Filmic';s.view_settings.look='Medium High Contrast'
s.render.resolution_x=1440;s.render.resolution_y=900;s.render.resolution_percentage=100
for area in b.context.screen.areas:
    if area.type=='VIEW_3D':
        area.spaces.active.region_3d.view_perspective='CAMERA'
        area.spaces.active.overlay.show_overlays=False
        area.spaces.active.shading.color_type='TEXTURE'
b.data.texts.new('SOURCES.txt').write('Scene extract: OSRF CitySim Apache 2.0 and gazebo_models by Nathan Koenig and contributors CC BY 3.0. Original meshes imported and transformed; gas pipe network, camera and local grade added. See NOTICE.md for URLs and changes.')
b.ops.file.pack_all()
b.ops.wm.save_as_mainfile(filepath=os.path.abspath('Residential.blend'),compress=True)
for n,camera in [('District',s.camera),('Detail',detail)]:
    s.camera=camera;s.render.filepath=os.path.abspath(n+'.png');b.ops.render.render(write_still=True)


