"""Round-3 independent diagnosis: compare patrol-standoff profiles vs review scans.

Uses reference.csv (ground truth, diagnostic only) to locate the drone relative
to the true riser positions, and instrument.csv (SLAM pos + scalar) for signal.
Separates horizontal patrol samples from vertical review scans by event windows.
"""
import json, sys
import numpy as np
from pathlib import Path

RES = Path(__file__).parent / 'Sunray-Next/residential/station/results'
PAD = np.array([9.547567399987427, -0.6600590331581002, 0.0])
RISE = {
    'rise0_0': (-16.42, -1.7638), 'rise0_1': (-16.42, -0.4183),
    'rise0_2': (-16.42, 1.3420), 'rise0_3': (-16.42, 3.1480),
    'rise1_0': (-11.8090, 3.6124), 'rise1_1': (-5.3527, 3.6124),
}

def load(run):
    d = RES / run
    ref = np.loadtxt(d/'reference.csv', delimiter=',', skiprows=1)
    ins = np.loadtxt(d/'instrument.csv', delimiter=',', skiprows=1)
    ev = json.loads((d/'events.json').read_text())
    t = ins[:, 0]
    truth = np.stack([np.interp(t, ref[:, 0], ref[:, k]) for k in (1, 2, 3)], 1)
    return d, ins, truth, ev

def windows(ev):
    """review windows: anomaly -> arrive free_tracer_resume"""
    out = []
    for i, e in enumerate(ev):
        if e[1] == 'anomaly':
            end = next((x[0] for x in ev[i:] if x[1]=='arrive' and x[2]=='free_tracer_resume'), None)
            out.append((e[0], end, e[2]))
    return out

def in_review(t, wins):
    m = np.zeros(len(t), bool)
    for a, b, _ in wins:
        m |= (t >= a) & (t <= (b if b else t[-1]))
    return m

def profile_line(ins, truth, mask, axis, lo, hi, label):
    """bin along-wall coordinate, report max signal / standoff / height"""
    t, sx, sy, sz, v = ins.T
    tx, ty, tz = truth.T
    along = tx if axis == 'x' else ty
    stand = (tx + 16.42) if axis == 'y' else (ty - 3.6124)  # west wall: tx-(-16.42); north: ty-3.6124
    sel = mask & (along > lo) & (along < hi)
    if sel.sum() == 0:
        print(f'  {label}: no samples'); return
    bins = np.arange(lo, hi + .25, .25)
    print(f'  {label}: {sel.sum()} samples, z median {np.median(tz[sel]):.2f}')
    for a, b in zip(bins[:-1], bins[1:]):
        m = sel & (along >= a) & (along < b)
        if m.sum() == 0: continue
        print(f'    along[{a:7.2f},{b:7.2f}) n={m.sum():3d} vmax={v[m].max():.4f} '
              f'vmean={v[m].mean():.4f} standoff={np.median(stand[m]):+.2f} z={np.median(tz[m]):.2f}')

def report(run, wall):
    d, ins, truth, ev = load(run)
    wins = windows(ev)
    t, sx, sy, sz, v = ins.T
    tx, ty, tz = truth.T
    rev = in_review(t, wins)
    print(f'=== {run} ({wall}) ===')
    found = next(e for e in ev if e[1]=='found')
    print(' found yaw=%.2f sign=%s' % (found[2]['yaw'], found[2]['sign']))
    for a, b, h in wins:
        m = (t >= a) & (t <= (b if b else t[-1]))
        if m.sum() == 0: continue
        i = np.argmax(v[m])
        tt, xx, yy, zz = t[m][i], tx[m][i], ty[m][i], tz[m][i]
        print(f' review t={a:.1f}-{b:.1f} u={h["u"]:.2f} peak={v[m].max():.4f} '
              f'at true=({xx:.2f},{yy:.2f},{zz:.2f}) standoff_x={xx+16.42:+.2f} standoff_y={yy-3.6124:+.2f}')
    if wall == 'west':
        # patrol on west wall: drone x ~ -18.1, y in [-2.6, 4.2]
        patrol = (~rev) & (tx < -17.0) & (tx > -19.5) & (ty > -2.8) & (ty < 4.4)
        profile_line(ins, truth, patrol, 'y', -2.8, 4.4, 'west patrol (true y)')
        for name, (wx, wy) in RISE.items():
            if not name.startswith('rise0'): continue
            m = patrol & (np.abs(ty - wy) < .35)
            if m.sum():
                print(f'    near {name} (y={wy}): n={m.sum()} vmax={v[m].max():.4f} '
                      f'standoff={np.median(tx[m]+16.42):+.2f} z={np.median(tz[m]):.2f}')
    else:
        patrol = (~rev) & (ty > 4.4) & (ty < 6.4) & (tx > -17.0) & (tx < -2.0)
        profile_line(ins, truth, patrol, 'x', -13.5, -3.5, 'north patrol (true x)')
        for name in ('rise1_0', 'rise1_1'):
            wx, wy = RISE[name]
            m = patrol & (np.abs(tx - wx) < .45)
            if m.sum():
                print(f'    near {name} (x={wx}): n={m.sum()} vmax={v[m].max():.4f} '
                      f'standoff={np.median(ty[m]-3.6124):+.2f} z={np.median(tz[m]):.2f}')
    # landing
    ref = np.loadtxt(d/'reference.csv', delimiter=',', skiprows=1)
    print(f' home_xy={np.linalg.norm(ref[-1,1:3]-ref[0,1:3]):.4f} last_z={ref[-1,3]:.3f}')
    print()

if __name__ == '__main__':
    report('fleet-NItbSHIf', 'west')     # neighbor rerun (rollback baseline)
    report('fleet-CCbyYqzi', 'west')     # neighbor with suppression (failed)
    report('fleet-XXbypG6j', 'west')     # neighbor isolated pass (with suppression)
    report('fleet-2h5ALjCr', 'north')    # crosswind_neg rerun fail
    report('fleet-Y4rmXiOC', 'north')    # crosswind_neg earlier pass
    report('fleet-xQaxYkmo', 'north')    # crosswind_neg with suppression fail