"""Probe the simulated concentration field to explain dilution asymmetries."""
import numpy as np
from pathlib import Path

BASE = Path(r'C:\Users\111\Doubao\chats\2026-12-22\new-chat-1\Sunray-Next\residential\station\results')


def probe(run, label, ys, zs):
    d = BASE / run
    with np.load(d / 'volume.npz') as f:
        c = f['c']; origin = f['origin']; h = float(f['h']); src = f['sources']
        wind = f['wind']
    shape = c.shape
    print(f'\n=== {label} ({run}) === wind={wind.tolist()}')
    print(f'grid shape={shape} h={h} origin={np.round(origin,2)}')
    for y in ys:
        for z in zs:
            # sample c along x at fixed y,z
            xs = np.arange(shape[0]) * h + origin[0] + h / 2
            j = int(round((y - origin[1]) / h - 0.5))
            k = int(round((z - origin[2]) / h - 0.5))
            if 0 <= j < shape[1] and 0 <= k < shape[2]:
                prof = c[:, j, k]
                i = int(prof.argmax())
                xm = xs[i]
                print(f'  y={y:.2f} z={z:.2f}: max c={prof.max():.5f} at x={xm:.2f}  (sources x={src[:,0].round(2)})')
            else:
                print(f'  y={y:.2f} z={z:.2f}: out of grid y-range')


probe('fleet-br9OLIAS', 'crosswind_neg', [3.6, 5.8, 6.44], [2.5, 3.4])
probe('fleet-zBEGFjab', 'neighbor', [3.74, 6.44], [2.5, 3.2])
