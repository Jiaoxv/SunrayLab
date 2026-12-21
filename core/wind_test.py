"""Two abrupt wind changes during one recorded SITL inspection."""
from scene import Scene,ROOT,read,Path,table,dump
from gas import plume,source,sensor,evaluate
from joint_fit import estimate
import sys,numpy as np
run=Path(sys.argv[1])
data=np.loadtxt(run/'flight.csv',delimiter=',')
data=data[data[:,7]==0]
s=Scene(read(ROOT/'config/scene.json'))
c=s.c
t=data[:,0];pos=data[:,1:4]+c['gas_offset_body_m']
ids=read(run/'report.json')['segments']
rows=[]
for seed in range(12):
    rng=np.random.default_rng(3100+seed)
    winds=np.array(c['wind_xy'])+rng.uniform([-.09,-.16],[.09,.16],(3,2))
    raw=np.zeros(len(t))
    for w,idx in zip(winds,np.array_split(np.arange(len(t)),3)):
        raw[idx]=plume(pos[idx],source(s,c['source_arcs']),dict(c,wind_xy=w))@c['strength']
    y=np.maximum(0,c['background']+sensor(t,raw,rng.uniform(.22,.42))+rng.normal(0,c['sigma'],len(t)))
    fit=estimate(s,t,pos,y,ids)
    score=evaluate(s,fit,c['source_arcs'])
    rows.append([3100+seed,score['tp'],score['fp'],score['fn'],winds.tolist(),fit['arcs_m'],score['errors_m']])
table('gusts.csv','seed,tp,fp,fn,wind_vectors,estimates,errors_m',rows)
tp,fp,fn=np.array([r[1:4] for r in rows]).sum(0)
dump('gusts.json',dict(tp=tp,fp=fp,fn=fn,recall=tp/(tp+fn),mae=np.mean(sum([r[6] for r in rows],[]))))

