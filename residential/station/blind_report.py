"""Self-contained post-flight comparison. No browser network requests."""
from pathlib import Path
import json,sys,os
import numpy as np

def record(folder,base):
    def read(name):return json.loads((folder/name).read_text())
    row=read('check.json')
    fixture=read('fixture.json')
    row['model']='转换网格' if fixture.get('mesh')=='baked' else '旧版场景'
    row['outline']=(np.array([e['a'] for e in fixture['edges'] if e['id'].startswith('main')])-fixture['pad'])[:,:2].round(3).tolist()
    row['track']=[]
    for name in ('reference','fusion'):
        a=np.loadtxt(folder/(name+'.csv'),delimiter=',',skiprows=1)
        row['track'].append(a[::max(1,len(a)//1200),:3].round(3).tolist()+[a[-1,:3].tolist()])
    row['corners']=[[t,*v['point'][:2]] for t,k,v,p in read('events.json') if k=='bend'] if (folder/'events.json').exists() else []
    row['files']={label:os.path.relpath(folder/name,base).replace(os.sep,'/') for label,name in [('三维回放','Station.html'),('Blender','DigitalTwin.blend'),('表面网格','Survey.glb'),('验收数据','check.json'),('任务记录','task.log'),('示踪实验','Tracer.html')] if (folder/name).is_file()}
    return row

def report(base,folders):
    runs=[record(d,base) for d in folders]
    page=Path(__file__).with_name('blind_view.html').read_text()
    (base/'Review.html').write_text(page.replace('/*RUNS*/',json.dumps(runs,ensure_ascii=False).replace('</','<\\/')),encoding='utf8')
if __name__=='__main__':report(Path(sys.argv[1]),list(map(Path,sys.argv[2:])))
