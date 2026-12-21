"""Package original numerical flight, depth and point returns for offline replay."""
from pathlib import Path
import sys,base64,json
import numpy as np
def read(p):return json.loads(p.read_text())
def data(folder):
    f,r=[np.loadtxt(folder/(name+'.csv'),delimiter=',',skiprows=1) for name in ('fusion','reference')]
    t=f[:,0]
    truth=np.stack([np.interp(t,r[:,0],v) for v in r[:,1:4].T],1)
    e=np.linalg.norm(f[:,1:4]-truth,axis=1)
    shots=[]
    limit=8.4 if "F" in read(folder/"audit.json")["tallies"] else -.6
    for file in sorted(folder.glob('frame_*.npz')):
        z=np.load(file)
        depth=np.nan_to_num(z['depth'],nan=0,posinf=0,neginf=0)
        # One byte per pixel. 0 denotes invalid, 1..255 is range to 6 m.
        gray=(depth.clip(0,6)*42.5).round().astype('uint8')
        scan=z['scan']+z['estimate']
        x,y,h=scan.T
        pick=scan[(x<.3)&(x>-5.6)&(y>-8.4)&(y<limit)&(h>.18)&(h<5.6)]
        shots.append([int(file.stem.split('_')[1])*.01,base64.b64encode(gray.tobytes()).decode(),pick[:,:2].round(2).tolist()])
    return dict(summary=read(folder/'audit.json'),events=read(folder/'events.json'),shots=shots,
        gas=read(folder/'gas_report.json'),track=np.c_[f[:,:4],truth,e,f[:,4:6]].round(4).tolist())
if __name__=='__main__':
    html=Path(__file__).with_name('viewer.html').read_text(encoding='utf8')
    payload=json.dumps([data(Path(p)) for p in sys.argv[2:]],allow_nan=False,separators=(',',':'))
    Path(sys.argv[1]).write_text(html.replace('__FLIGHTS__',payload),encoding='utf8')


