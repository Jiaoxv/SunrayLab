"""Sample concentration along the walls to pin down plume geometry."""
import numpy as np
from pathlib import Path

BASE = Path(r'C:\Users\111\Doubao\chats\2026-12-22\new-chat-1\Sunray-Next\residential\station\results')


def sample_line(run, label, axis, fixed, sweep, z):
    d = BASE / run
    with np.load(d / 'volume.npz') as f:
        c = f['c']; origin = f['origin']; h = float(f['h']); src = f['sources']; wind = f['wind']
    shape = c.shape
    k = int(round((z - origin[2]) / h - 0.5))
    print(f'\n=== {label} ({run}) wind={wind.tolist()} z={z} ===')
    print('sources:', np.round(src, 2).tolist())
    out = []
    for val in sweep:
        if axis == 'x':
            i = int(round((val - origin[0]) / h - 0.5))
            j = int(round((fixed - origin[1]) / h - 0.5))
        else:
            i = int(round((fixed - origin[0]) / h - 0.5))
            j = int(round((val - origin[1]) / h - 0.5))
        if 0 <= i < shape[0] and 0 <= j < shape[1] and 0 <= k < shape[2]:
            cv = float(c[i, j, k])
        else:
            cv = np.nan
        out.append((val, cv))
    for val, cv in out:
        print(f'  {axis}={val:7.2f}  c={cv:.5f}')


# neighbor: west wall at x=-16.42, sources at y=-1.76,-0.42 ; plume drifts north
sample_line('fleet-zBEGFjab', 'neighbor west wall', axis='y', fixed=-16.42,
            sweep=np.arange(-2.6, 3.7, 0.4), z=3.2)
# crosswind_neg: north wall risers at y=3.61, sources at x=-11.81,-5.35
sample_line('fleet-br9OLIAS', 'crosswind_neg north wall', axis='x', fixed=6.44,
            sweep=np.arange(-14.6, -3.4, 0.8), z=2.5)
