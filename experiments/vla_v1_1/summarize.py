"""Aggregate completed flights. Never pass evaluation metadata into the predictor."""
from study import EXT
from verify import *
from collections import defaultdict
def read(p):
    with p.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def completed(p):
    return [r for r in read(OUT/p) if r['split']=='extra' and r['exit']=='0']
wind={}
for p in sorted((EXT/'validation').rglob('summary.csv')):
    for r in read(p):
        key=r['run'].removeprefix('fleet-')
        w=tuple(json.loads(r['wind_xy']))
        if key in wind:assert wind[key]==w
        wind[key]=w
metrics=['frozen','velocity','zero','mask_image','mask_command','fit_full','fit_motion','fit_no_image','fit_no_command']
def group(rows,func,weighted):
    result=[];groups=defaultdict(list)
    for r in rows:groups[str(func(r))].append(r)
    for name,g in sorted(groups.items()):
        n=np.array([int(r['n']) for r in g])
        avg={k:np.average([float(r[k]) for r in g],weights=n if weighted else None) for k in metrics}
        result.append(dict(group=name,runs=len(g),samples=n.sum(),**avg))
    return result
flights=completed('flights_cm.csv')
assert len(flights)==36 and sum(int(r['n']) for r in flights)==12196
table('wind_cm.csv',group(flights,lambda r:wind.get(r['run'],'unknown'),False))
table('commands_cm.csv',group(completed('stages_cm.csv'),lambda r:r['command'],True))
diff=np.array([float(r['frozen'])-float(r['velocity']) for r in flights])
ci=np.percentile(np.random.default_rng(142).choice(diff,(10000,len(diff))).mean(1),[2.5,97.5])
print('paired delta vs velocity cm',diff.mean(),'bootstrap',ci)
for r in read(OUT/'wind_cm.csv'):print(r['group'],r['runs'],r['frozen'],r['velocity'])

