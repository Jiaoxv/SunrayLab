"""Train a tiny language-conditioned pixel policy and export portable weights."""
from pathlib import Path
import json
import torch as t
from torch import nn
t.manual_seed(312)
t.set_num_threads(4)
dev='cuda' if t.cuda.is_available() else 'cpu'
print(dev,flush=True)
vocab='红蓝黄'
# Character presence features; unknown characters ignored.
phrases=['飞到{}色标记上方','检查{}标','靠近{}色目标','去{}点悬停']
net=nn.Sequential(nn.Linear(6,24),nn.ReLU(),nn.Linear(24,1)).to(dev)
opt=t.optim.Adam(net.parameters(),lr=.025)
def sample(n):
    # 3 targets, 13 distractors. Shared pixel network, no position input.
    rgb=t.rand(n,16,3,device=dev)*.43
    base=t.tensor([[1,.12,.18],[.08,.43,1],[1,.84,.04]],device=dev)
    rgb[:,:3]=(base+.14*t.rand(n,3,3,device=dev)-.07).clamp(0,1)
    target=t.randint(3,(n,),device=dev)
    codes=t.tensor([[float(c in p.format(col)) for c in vocab] for p in phrases for col in vocab],device=dev)
    text=codes[target+3*t.randint(4,(n,),device=dev)]
    return net(t.cat([rgb,text[:,None].expand(-1,16,-1)],2)).squeeze(-1),target
for step in range(400):
    s,y=sample(256)
    loss=nn.functional.cross_entropy(s,y)
    opt.zero_grad()
    loss.backward()
    opt.step()
with t.no_grad():
    s,y=sample(5000)
    print('test correct:',(s.argmax(1)==y).sum().item(),'/5000; max background:',s[:,3:].max().item(),'min positive:',s.gather(1,y[:,None]).min().item())
    weights=[p.cpu().tolist() for p in net.parameters()]
Path(__file__).with_name('policy.js').write_text('const policy = '+json.dumps(weights)+';',encoding='utf8')
