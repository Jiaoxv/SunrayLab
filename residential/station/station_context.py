"""Package Blender reference texture in an offline station, separated from observations."""
from pathlib import Path
import json,struct,base64,sys
import numpy as np
from scipy.spatial.transform import Rotation

def package(d):
    glb=(d/'Context.glb').read_bytes()
    end=20+struct.unpack_from('<I',glb,12)[0]
    g=json.loads(glb[20:end])
    def view(k):
        b=g['bufferViews'][k];start=end+8+b.get('byteOffset',0)
        return glb[start:start+b['byteLength']]
    def read(k):
        a=g['accessors'][k]
        return np.frombuffer(view(a['bufferView']),{5126:'<f4',5123:'<u2',5125:'<u4'}[a['componentType']])
    node=next(n for n in g['nodes'] if 'mesh' in n and 'baseColorTexture' in g['materials'][g['meshes'][n['mesh']]['primitives'][0]['material']]['pbrMetallicRoughness'])
    p=g['meshes'][node['mesh']]['primitives'][0]
    xyz=read(p['attributes']['POSITION']).reshape(-1,3)*node.get('scale',[1]*3)
    xyz=Rotation.from_quat(node.get('rotation',[0,0,0,1])).apply(xyz)+node.get('translation',[0]*3)
    xyz=xyz[:,[0,2,1]]*[1,-1,1]
    mat=g['materials'][p['material']]['pbrMetallicRoughness']['baseColorTexture']
    tex=g['textures'][mat['index']]
    image=g['images'][tex['source']]
    data=dict(xyz=xyz.round(5).ravel().tolist(),indices=read(p['indices']).tolist(),
        uv=read(p['attributes']['TEXCOORD_'+str(mat.get('texCoord',0))]).tolist(),
        image='data:'+image['mimeType']+';base64,'+base64.b64encode(view(image['bufferView'])).decode())
    html=(d/'Station.html').read_text()
    start=html.index('<script>window.archive=')
    stop=html.index('</script>',start)+9
    archive=html[start:stop]
    web=Path('web')
    html=(web/'index.html').read_text()
    for file in ['vendor/three.js','vendor/vue.js','ui.js']:
        html=html.replace('<script src="'+file+'"></script>','<script>'+(web/file).read_text().replace('</script','<\\/script')+'</script>')
    html=html.replace('<link rel="stylesheet" href="ui.css">','<style>'+(web/'ui.css').read_text()+'</style>')
    html=html.replace('<!-- archive -->','<script>window.lab='+(web/'defect.json').read_text()+';window.reference='+json.dumps(data)+'</script>'+archive)
    (d/'Station.html').write_text(html)
if __name__=='__main__':package(Path(sys.argv[1]))
