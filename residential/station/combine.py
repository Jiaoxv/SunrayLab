"""Register independent sorties by their recorded launch frames for display only."""
from server import Feed,get_json
from branches import refine
import sys,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

def combine(target,folders,automatic=False):
    station=Feed(target)
    segments=[];gases=[];runs=[];metrics={}
    if automatic:
        from register import solve
        processed={f:refine(f) for f in folders}
        offsets,checks=solve(folders,processed)
        metrics['registration']=checks
        print(checks,flush=True)
    for index,folder in enumerate(folders):
        if automatic:
            pad=dict(side=['west','east','north'][index],yaw=[0,np.pi,-np.pi/2][index],origin=offsets[index])
        else:pad=get_json(folder/'pad.json',None)
        if (folder/'exit.txt').read_text().strip()!='0':raise RuntimeError('failed sortie')
        runs.append(folder.name)
        rot=Rotation.from_euler('z',pad['yaw']);shift=np.array(pad['origin'])
        files=sorted(folder.glob('frame_*.npz'))
        with np.load(files[0]) as f:start=float(f['t'])
        offset=(station.mapping.history[-1]['t']+1 if station.mapping.history else 0)-start
        station.mapping.previous=None
        def project(v):return (rot.apply(v)+shift).round(4).tolist()
        lines,dx,stats,interp=processed[folder] if automatic else refine(folder)
        metrics[folder.name]=stats
        print(stats,flush=True)
        for g in lines:
            g.update(a=project(g['a']),b=project(g['b']),t=g['t']+offset,
                     observed=[[s,t+offset] for s,t in g['observed']],side=pad['side'])
            segments.append(g)
        report=get_json(folder/'gas.json',None)
        if report:
            gases.append(dict(t=report['observed_at']+offset,points=[project([x,y+interp(y),z]) for x,y,z in report['points']]))
        for k,f in enumerate(files):
            station.chunks.append(station.mapping.integrate(f,(rot,shift+rot.apply([0,dx.get(k,0.),0]),offset,pad['side'])))
        print(pad['side'],len(files),flush=True)
    station.details=dict(side='multi',run='SITL / '+str(len(runs))+' SORTIES',runs=runs,segments=segments,
        automatic=automatic,graph=metrics,gases=gases,complete=True,success=True)
    station.write_output(target)
if __name__=='__main__':combine(Path(sys.argv[1]),[Path(x) for x in sys.argv[2:] if x!='--lidar'],'--lidar' in sys.argv)
