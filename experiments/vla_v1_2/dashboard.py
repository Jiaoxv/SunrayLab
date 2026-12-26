from prepare import *
from verify import archive
import json
def rows(name):
    with (HERE/name).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
h,_=archive()
images={float(a['t']):a for a in h}
frames=rows('timeline.csv')
for row in frames:
    a=images[float(row['t'])]
    assert a['color']=='rgb'
    row.update(rgb=a['rgb'],depth=a['depth'],old=a['vla'][row['cmd']],target=json.loads(row['target']),pred=json.loads(row['pred']))
payload=dict(folds=json.loads((HERE/'freeze.json').read_text())['scores'],frames=frames,flights=[r for r in rows('flights.csv') if r['split']=='extra'],stages=rows('stages.csv'),summary=json.loads((HERE/'summary.json').read_text()))
(HERE/'VLA_1_2.html').write_text((HERE/'template.html').read_text('utf8').replace('/*DATA*/',json.dumps(payload,ensure_ascii=False,separators=(',',':'))),'utf8')

