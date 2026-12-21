import bpy as b,numpy as np
p=b.data.objects['Observed flight path']
q=b.data.objects['Sunray-150 | model_states ENU']
s=b.context.scene
coords=np.array([pt.co[:3] for pt in p.data.splines[0].points])
d=np.r_[0.,np.linalg.norm(np.diff(coords,axis=0),axis=1).cumsum()]
p.data.animation_data_clear()
for f in [800,1100,1277,1500,2240,3022]:
 s.frame_set(f)
 i=np.argmin(np.linalg.norm(coords-np.array(q.location),axis=1))
 p.data.bevel_factor_mapping_end='SPLINE'
 p.data.bevel_factor_end=d[i]/d[-1]
 b.context.view_layer.update()
 o=p.evaluated_get(b.context.evaluated_depsgraph_get());w=o.to_mesh()
 c=np.array([v.co for v in w.vertices[-12:]]).mean(0)
 print('CHECK',i,coords[i],c,np.linalg.norm(coords[i]-c))
 o.to_mesh_clear()
