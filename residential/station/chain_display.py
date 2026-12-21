"""Small event index for offline playback. No reference positions."""
import json
from pathlib import Path

def markers(events):
    items=[]
    for t,tag,row,_ in events:
        if tag=='frontier' and 'action' in row:
            label={'left':'发现左转','right':'发现右转','drop':'末端下接管','loop':'闭环'}[row['action']]
        elif tag=='base_gap':label='近地补扫'
        elif tag=='route':
            label={'north':'转往北侧','east':'转往东侧','return':'原路返回','hold':'通道受限'}[row['target']]
        else:continue
        items.append(dict(t=t,label=label))
    return items

def insert(dest):
    events=json.loads((dest/'events.json').read_text())
    items=markers(events)
    if not items:return
    path=dest/'Station.html'
    html=path.read_text()
    key=';window.meta='
    before,sep,after=html.rpartition(key)
    if not sep:raise RuntimeError('station lacks metadata')
    raw,sep,tail=after.partition('</script>')
    meta=json.loads(raw)
    meta['decisions']=items
    path.write_text(before+key+json.dumps(meta).replace('<',r'\u003c')+sep+tail)
