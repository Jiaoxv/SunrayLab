"""CPU train on eight development runs. Fix epochs, evaluate folds, freeze before comparison."""
from prepare import *
from policy12 import *
from vla_policy import TEXT
import torch as t,json
from torch import nn
t.set_num_threads(1)
SEEDS=[142,314,927]
MODES=['motion','no_image','no_command','full']
def read(rid):
    with np.load(CACHE/(rid+'.npz')) as z:return z['x'],z['y']
def train(x,y,mode,seed):
    t.manual_seed(seed)
    a=t.from_numpy(design(x,mode));b=t.tensor(rotate(y-x[:,240:243],x),dtype=t.float32)
    net=nn.Sequential(nn.Linear(a.shape[1],48),nn.ReLU(),nn.Linear(48,24),nn.ReLU(),nn.Linear(24,3))
    opt=t.optim.AdamW(net.parameters(),lr=.003)
    for _ in range(60):
        for ix in t.randperm(len(a)).split(192):
            loss=nn.functional.smooth_l1_loss(net(a[ix]),b[ix],beta=.035)
            opt.zero_grad();loss.backward();opt.step()
    w={}
    for i,l in enumerate(net[::2]):
        w['w'+str(i)]=l.weight.detach().numpy()
        w['b'+str(i)]=l.bias.detach().numpy()
    assert np.max(abs(apply(x,w,mode)-net(a).detach().numpy()))<1e-5
    return w
def err(y,p):return float(np.linalg.norm(y-p,axis=1).mean()*100)
def main():
    trainrows=[r for r in manifest() if r['split']=='train']
    assert [r['run'] for r in trainrows]==RUNS[:8]
    def join(rows):return [np.vstack(a) for a in zip(*(read(r['run']) for r in rows))]
    scores=[];scales=[0,.25,.5,.75,1.]
    for house in sorted({r['building'] for r in trainrows}):
        a=[r for r in trainrows if r['building']!=house]
        b=[r for r in trainrows if r['building']==house]
        x,y=join(a);xx,yy=join(b)
        row=dict(held=house,runs=[r['run'] for r in b],n=len(xx),velocity=err(yy,xx[:,240:243]))
        for mode in MODES:
            ds=np.stack([apply(xx,train(x,y,mode,s),mode) for s in SEEDS])
            row[mode]=[err(yy,adjust(xx,ds.mean(0)*scale)) for scale in scales]
        scores.append(row);print(row,flush=True)
    chosen={m:scales[np.argmin(np.mean([r[m] for r in scores],0))] for m in MODES}
    print('scales',chosen,flush=True)
    x,y=join(trainrows)
    hashes={}
    for m in MODES:
        weights=[train(x,y,m,s) for s in SEEDS]
        params={k:np.stack([w[k] for w in weights]) for k in weights[0]}
        file=HERE/('candidate.npz' if m=='full' else m+'.npz')
        np.savez_compressed(file,**params,text=TEXT,tasks=commands,scale=chosen[m])
        hashes[m]=hashlib.sha256(file.read_bytes()).hexdigest()
    (HERE/'freeze.json').write_text(json.dumps(dict(train=RUNS[:8],n=len(x),scores=scores,scales=scales,chosen=chosen,seeds=SEEDS,sha256=hashes,torch=t.__version__),indent=2),'utf8')
if __name__=='__main__':main()

