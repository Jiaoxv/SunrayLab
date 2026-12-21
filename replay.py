from pathlib import Path
import csv, json,sys,numpy as np
root=Path(__file__).resolve().parent
batch=Path(sys.argv[1])
def load(case):
    d=batch/case
    def read(n):return json.loads((d/(n+'.json')).read_text(encoding='utf8'))
    meta=read('summary')
    frame=np.loadtxt(d/'measurements.csv',delimiter=',',skiprows=1)
    samples=np.load(d/'scan_samples.npz')
    assert len(samples.files)==meta['scans']
    raw=[samples[k][::4].astype(float).round(3).tolist() for k in samples.files]
    assert len(frame)==len(read('final_fit')['prediction'])
    return dict(first=sorted(read('first_fit')['fit']['arcs_m']),m=meta,rows=frame.round(6).tolist(),events=read('events'),dots=raw,pred=np.round(read('final_fit')['prediction'],5).tolist())
data=dict(static=load('static'),surprise=load('surprise'),pipe=json.loads((root/'core/config/scene.json').read_text())['pipe'])
text=(root/'view.html').read_text(encoding='utf8').replace('__DATA__',json.dumps(data,separators=(',',':')))
Path(sys.argv[2]).write_text(text,encoding='utf8')
