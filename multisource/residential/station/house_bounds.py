import bpy as b, numpy as np,json
from pathlib import Path
sizes={}
for i in range(1,4):
    name='house_'+str(i)
    b.ops.wm.read_factory_settings(use_empty=True)
    b.ops.wm.collada_import(filepath=str(next((Path.cwd().parent/'assets/gazebo_models-master'/name/'meshes').glob('*.dae'))),import_units=False)
    b.context.view_layer.update()
    xyz=np.array([list(o.matrix_world@v.co) for o in b.data.objects if o.type=='MESH' for v in o.data.vertices])*1.5
    print('EXTENT',name,xyz.min(0),xyz.max(0))
    sizes[name]=[xyz.min(0).tolist(),xyz.max(0).tolist()]
    b.ops.object.select_all(action='SELECT')
    b.ops.export_mesh.stl(filepath=str(Path.cwd()/(name+'.stl')),global_scale=1.5,use_selection=True)
Path('house_sizes.json').write_text(json.dumps(sizes,indent=1))
