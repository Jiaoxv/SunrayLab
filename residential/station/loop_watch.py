"""Read-only monitoring of the current simulation's independent score streams."""
from pathlib import Path
import sys,numpy as np
a=Path(sys.argv[1])
def read(name):
    rows=(a/(name+'.csv')).read_text().splitlines()[1:]
    return np.array([list(map(float,r.split(',')[:8])) for r in rows if len(r.split(','))>=8])
r=read('reference');p=read('fusion')
q=np.column_stack([np.interp(p[:,0],r[:,0],v) for v in r[:,1:4].T])
err=np.linalg.norm(p[:,1:4]-q,axis=1)
print('time, estimate, actual, error',p[-1,0],p[-1,1:4].round(3),q[-1].round(3),round(err[-1],3))
print('peak',round(err.max(),3),'gap',round(np.diff(p[:,0]).max(),3))
