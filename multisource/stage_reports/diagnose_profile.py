"""Signal profile along the walls + zero-source noise floor + riser branch check."""
import json
import numpy as np
from pathlib import Path
from scipy.spatial.transform import Rotation

BASE = Path(r'C:\Users\111\Doubao\chats\2026-12-22\new-chat-1\Sunray-Next\residential\station\results')


def signal_profile(run, label, t0, t1, axis='y'):
    d = BASE / run
    rows = np.loadtxt(d / 'instrument.csv', delimiter=',', skiprows=1)
    t, x, y, z, v = rows.T
    m = (t >= t0) & (t <= t1)
    coord = y if axis == 'y' else x
    print(f'\n=== {label}: signal vs {axis} (t {t0:.0f}-{t1:.0f}) ===')
    for lo, hi in [(-3, -2), (-2, -1), (-1, 0), (0, 1), (1, 2), (2, 3), (-2.5, 3.5)]:
        sel = m & (coord >= lo) & (coord < hi)
        if sel.any():
            print(f'  {axis} [{lo:+.1f},{hi:+.1f}): n={sel.sum()} max_signal={v[sel].max():.5f} mean={v[sel].mean():.5f}')


def zero_noise(run):
    d = BASE / run
    rows = np.loadtxt(d / 'instrument.csv', delimiter=',', skiprows=1)
    v = rows[:, 4]
    print(f'\n=== zero-source noise floor ({run}) ===')
    print(f'  n={len(v)} max={v.max():.6f} mean={v.mean():.6f} std={v.std():.6f} '
          f'p99={np.percentile(v,99):.6f} p99.9={np.percentile(v,99.9):.6f}')


def riser_branches(run, label, t0, t1, yaw, sign):
    """Check whether the point cloud contains two separate riser branches."""
    from pipe_route import recent
    import sys
    d = BASE / run
    sys.path.insert(0, str(Path(r'C:\Users\111\Doubao\chats\2026-12-22\new-chat-1\Sunray-Next\residential\station')))
    # recent returns local-frame points already rotated by -yaw
    q = recent(d, t0, yaw)
    if not len(q):
        print(f'\n=== {label}: no points ===')
        return
    # restrict to a vertical slice: forward (x) near wall, z>2.6
    xs, ys, zs, ts = q.T
    wall = xs[(xs > 1.0) & (xs < 6.0) & (zs > 2.6)]
    print(f'\n=== {label}: point cloud {len(q)} pts, wall-band {len(wall)} pts ===')
    # histogram lateral (sign*ys) to see branches
    lat = sign * ys[(xs > 1.0) & (xs < 6.0) & (zs > 2.6)]
    if len(lat):
        hist, edges = np.histogram(lat, bins=np.arange(-4, 4, .1))
        peaks = edges[:-1][hist >= 60]
        print(f'  lateral histogram peaks (>=60pts/0.1m bin) at: {np.round(peaks,2).tolist()}')


signal_profile('fleet-zBEGFjab', 'neighbor west wall scan', 172, 200, axis='y')
signal_profile('fleet-zBEGFjab', 'neighbor north wall scan', 83, 150, axis='x')
zero_noise('fleet-m3uCHaaf')
# west wall yaw=2pi sign=-1; north wall yaw=4.71 sign=-1
riser_branches('fleet-zBEGFjab', 'neighbor west wall risers', 172, 200, 2*np.pi, -1)
riser_branches('fleet-zBEGFjab', 'neighbor north wall risers', 90, 140, 4.712, -1)
