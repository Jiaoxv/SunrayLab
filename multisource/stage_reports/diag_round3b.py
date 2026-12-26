"""Round-3 focused checks: (1) defer predicate at rise1_1, (2) home return drift."""
import json
import numpy as np
from pathlib import Path
RES = Path(__file__).parent / 'Sunray-Next/residential/station/results'

def load(run):
    d = RES/run
    ref = np.loadtxt(d/'reference.csv', delimiter=',', skiprows=1)
    ins = np.loadtxt(d/'instrument.csv', delimiter=',', skiprows=1)
    ev = json.loads((d/'events.json').read_text())
    t = ins[:,0]
    truth = np.stack([np.interp(t, ref[:,0], ref[:,k]) for k in (1,2,3)],1)
    return d, ins, truth, ev, ref

def defer_check(run):
    d, ins, truth, ev, ref = load(run)
    t,sx,sy,sz,v = ins.T
    tx,ty,tz = truth.T
    print(f'=== {run}: time-ordered north-wall pass near rise1_1 (x=-5.35) ===')
    # north wall patrol samples, time ordered, x in [-7,-3.5]
    m = (ty>4.4)&(ty<6.4)&(tx>-7.2)&(tx<-3.5)
    idx = np.flatnonzero(m)
    idx = idx[np.argsort(t[idx])]
    # find the anomaly time to know when review happened
    anom = [e[0] for e in ev if e[1]=='anomaly']
    print(' anomaly times:', [round(a,1) for a in anom])
    prev=[]
    for i in idx:
        if tx[i] > -6.2 and tx[i] < -4.6:
            print(f'  t={t[i]:6.1f} x={tx[i]:6.2f} stand={ty[i]-3.6124:+.2f} v={v[i]:.4f}')
    print()

def home_check(run):
    d, ins, truth, ev, ref = load(run)
    print(f'=== {run}: home return ===')
    joined = next((e for e in ev if e[1]=='joined'), None)
    complete = next((e for e in ev if e[1]=='complete'), None)
    print(' joined t=%.1f' % joined[0] if joined else ' no joined')
    print(' complete t=%.1f' % complete[0] if complete else ' no complete')
    # last 12 reference samples
    print(' last reference (t,x,y,z):')
    for r in ref[-12:]:
        print(f'   t={r[0]:6.1f} x={r[1]:+.3f} y={r[2]:+.3f} z={r[3]:.3f}')
    print(f' home_xy={np.linalg.norm(ref[-1,1:3]-ref[0,1:3]):.4f}')
    # fusion error at end
    err = np.loadtxt(d/'error.csv', delimiter=',', skiprows=1)
    print(f' final fusion err norm={err[-1,4]:.3f} (ex={err[-1,1]:+.3f} ey={err[-1,2]:+.3f})')
    print()

if __name__=='__main__':
    defer_check('fleet-2h5ALjCr')   # crosswind_neg fail
    defer_check('fleet-Y4rmXiOC')   # crosswind_neg pass
    home_check('fleet-NItbSHIf')    # neighbor patrol=false (home 0.5016)
    home_check('fleet-Y4rmXiOC')    # pass (home 0.1104)
    home_check('fleet-INoc0vDz')    # crosswind_pos pass