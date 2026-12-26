"""Offline single-source experiment on a completed patrol. No control interface."""
import json,sys
from pathlib import Path
import numpy as np
from tracer_flow import Flow

def response(t,raw,tau=.8):
    y=np.zeros_like(raw)
    for i,k in enumerate(-np.expm1(-np.diff(t)/tau),1):
        y[i]=y[i-1]+k*(raw[i]-y[i-1])
    return y

def fit(A,y,candidates,sigma):
    norm=np.linalg.norm(A,axis=0)
    score=(y@A)/np.maximum(norm,1e-12)
    j=int(np.argmax(score))
    if score[j]<6*sigma or norm[j]<.01:return None
    return candidates[j].tolist()

def library(edges,t,pos,wind):
    corners=np.array([e['a'][:2] for e in edges])
    model=Flow(corners,wind)
    k=model.index(pos)
    candidates=[]
    for e in edges:
        a,b=np.array(e['a'][:2]),np.array(e['b'][:2])
        candidates.extend(np.linspace(a,b,int(np.ceil(np.linalg.norm(a-b)/.35)),endpoint=False))
    raw=np.stack([model.field(p).ravel()[k] for p in candidates],axis=1)
    return response(t,raw),np.array(candidates)

def trial(d):
    load=lambda name:json.loads((d/name).read_text())
    fixture=load('fixture.json')
    true=np.array([e['a'] for e in fixture['edges'] if e['id'].startswith('main')])-fixture['pad']
    edges=[e for e in load('observations.json')['segments'] if e['axis']!='z']
    if len(edges)!=4:raise ValueError('closed header required')
    ref,obs=[np.loadtxt(d/(key+'.csv'),delimiter=',',skiprows=1) for key in ('reference','fusion')]
    obs=obs[obs[:,3]>1.8][::2]
    t=obs[:,0]
    xy=np.array([np.interp(t,ref[:,0],z) for z in ref[:,1:3].T]).T
    rng=np.random.default_rng(310);rng2=np.random.default_rng(311);sigma=.002
    results=[]
    for i,wind in enumerate([[-1,.25],[.25,1],[1,-.25],[-.25,-1]]):
        src=.57*true[i,:2]+.43*true[(i+1)%4,:2]
        f=Flow(true[:,:2],wind,h=.24,diff=.21,margin=.55)
        field=f.field(src)
        signal=response(t,field.ravel()[f.index(xy)],.9)
        model,candidates=library(edges,t,obs[:,1:3],np.array(wind)+[.025,-.015])
        noise=rng.normal(0,sigma,len(t))
        guess=fit(model,signal+noise,candidates,sigma)
        ctrl=fit(model,noise,candidates,sigma)
        wind2=np.array(wind,dtype=float)
        wind2[np.argmin(abs(wind2))]*=-1
        f2=Flow(true[:,:2],wind2,h=.24,diff=.21,margin=.55)
        field2=f2.field(src)
        signal2=response(t,field2.ravel()[f2.index(xy)],.9)
        model2,candidates2=library(edges,t,obs[:,1:3],wind2+[.025,-.015])
        if not np.allclose(candidates,candidates2):raise ValueError('candidate grid mismatch')
        noise2=rng2.normal(0,sigma,len(t))
        paired=np.vstack([model,model2])
        joint=fit(paired,np.r_[signal+noise,signal2+noise2],candidates,sigma)
        joint_control=fit(paired,np.r_[noise,noise2],candidates,sigma)
        results.append(dict(wind=wind,source=src.tolist(),prediction=guess,
            wind2=wind2.tolist(),paired=joint,paired_false_positive=joint_control is not None,
            paired_error=None if joint is None else float(np.linalg.norm(src-joint)),
            field2=np.round(field2.T,6).tolist(),
            error=None if guess is None else float(np.linalg.norm(src-guess)),
            false_positive=ctrl is not None,mass_error=abs(float((field*f.removal).sum())-1),
            divergence=f.div,peak=float(signal.max()),field=np.round(field.T,6).tolist(),
            origin=f.org.tolist(),step=f.h))
    payload=dict(runs=results,outline=true[:,:2].tolist(),path=xy.round(3).tolist(),t=t.tolist())
    (d/'tracer.json').write_text(json.dumps(payload))
    page=Path(__file__).with_name('tracer_view.html').read_text()
    (d/'Tracer.html').write_text(page.replace('/*TRACER*/',json.dumps(payload)))
    print([(v['error'],v['paired_error'],v['false_positive'],v['paired_false_positive']) for v in results])
if __name__=='__main__':trial(Path(sys.argv[1]))
