"""Build an offline HTML replay from one or more audited SITL folders."""
import csv,json,sys
from pathlib import Path
def read(f):return json.loads(f.read_text())
def case(p):
    def rows(name):
        with open(p/name) as f:
            next(f)
            return [[round(float(x),4) for x in r] for r in csv.reader(f)]
    a=rows('flight.csv');events=read(p/'events.json')
    gas=rows('gas.csv')
    variant=p/'variant.json'
    cfg=read(variant if variant.exists() else Path(__file__).parent/'core/config/scene.json')
    path=cfg['pipe']
    if 'branch' in cfg:path[2:2]=cfg['branch'][::-1]
    import xml.etree.ElementTree as ET
    posts=[list(map(float,m.findtext('pose').split()[:2])) for m in ET.parse(p/'sunray.world').findall('world/model') if m.get('name').startswith('obstacle_')]
    return dict(path=path,posts=posts,name=p.name,a=a,report=read(p/'report.json'),audit=read(p/'audit.json'),
        gas=[r[-1] for r in gas],spawn=next((e[0] for e in events if e[1]=='spawn'),1e6),
        visits=[e[3] for e in events if e[1]=='arrive' and e[2]==1])
template=Path(__file__).with_name('air_view.html').read_text(encoding='utf8')
Path(sys.argv[1]).write_text(template.replace('DATA_HERE',json.dumps([case(Path(p)) for p in sys.argv[2:]])),encoding='utf8')

