"""Rebuild the surveyed mesh in the post-optimized trajectory frame."""
import sys
from pathlib import Path
import numpy as np
from reconstruct import Incremental,Rotation

def export(folder,dest):
    table=np.loadtxt(dest/'offsets.csv',delimiter=',',skiprows=1)
    model=Incremental()
    for f in sorted(folder.glob('frame_*.npz')):
        t=int(f.stem[6:])/1000
        shift=np.array([np.interp(t,table[:,0],a) for a in table[:,1:].T]+[0.])
        model.integrate(f,(Rotation.identity(),shift,0,'graph'))
    model.export(dest)
    print(len(model.history),len(model.seen),len(model.simplices))
if __name__=='__main__':export(*map(Path,sys.argv[1:]))
