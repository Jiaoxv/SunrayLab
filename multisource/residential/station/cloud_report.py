"""Portable dashboard built from evidence files, with no remote dependencies."""
import sys,json,csv
from pathlib import Path
import numpy as np

def report(dest):
    def read(name):return json.loads((dest/name).read_text())
    stats=read('cloud.json')
    scores=[]
    for score in [dest/'graph'/'score.json']+sorted(dest.glob('*/score.json')):
        if score.parent.name=='graph' and scores:continue
        if not (score.parent/'comparison.csv').exists():continue
        result=json.loads(score.read_text())
        errors=np.loadtxt(score.parent/'comparison.csv',delimiter=',',skiprows=1)
        result['curve']=np.round(errors[::5,:],5).tolist()
        scores.append(result)
    nav={}
    with (dest/'navigation.csv').open() as f:
        for r in csv.DictReader(f):
            nav.setdefault(r['label'],[]).append([round(float(r[k]),4) for k in ('t','x','y','gx','gy','offset','clearance')])
    trials=read('nav_trials.json')
    data=dict(detours=read('detours.json'),cloud=stats,paths=nav,slam=scores,gas=read('gust_trials.json'),
              tests=[sum(r['passed'] for r in trials),len(trials)],
              flight={k:v for k,v in read('exploration.json').items() if k in
                ('rmse_m','source_pass_count','mean_source_deviation_m','duration_s','actual_path_m')})
    html=Path(__file__).with_name('web').joinpath('cloud.html').read_text()
    (dest/'Review.html').write_text(html.replace('__DATA__',json.dumps(data,allow_nan=False)))
if __name__=='__main__':report(Path(sys.argv[1]))
