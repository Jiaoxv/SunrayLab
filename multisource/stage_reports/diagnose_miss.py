"""Diagnose why the reverse-crosswind and neighbor scenarios miss sources.

Reads real instrument.csv + volume.npz from the two failing runs and reports,
for each injected source, the drone's closest approach, the max scalar reading
within a plume window, and the along-wall coordinate at peak. Purely offline
analysis of recorded truth; never imported by the controller.
"""
import json
import numpy as np
from pathlib import Path

BASE = Path(r'C:\Users\111\Doubao\chats\2026-12-22\new-chat-1\Sunray-Next\residential\station\results')


def analyze(run, label):
    d = BASE / run
    rows = np.loadtxt(d / 'instrument.csv', delimiter=',', skiprows=1)
    t, x, y, z, v = rows.T
    with np.load(d / 'volume.npz') as f:
        src = f['sources']
        wind = f['wind']
    print(f'\n=== {label} ({run}) ===')
    print(f'wind={wind.tolist()}  sources={src.tolist()}')
    print(f'trajectory: t {t.min():.1f}..{t.max():.1f}s, {len(t)} samples, '
          f'signal max={v.max():.5f}, signal mean={v.mean():.5f}')
    p = np.c_[x, y, z]
    for i, s in enumerate(src):
        d3 = np.linalg.norm(p[:, :3] - s, axis=1)
        j = int(d3.argmin())
        # window: samples within 3m horizontal of source
        d2 = np.linalg.norm(p[:, :2] - s[:2], axis=1)
        near = d2 < 3.0
        vnear = v[near]
        print(f'  source[{i}] {np.round(s,3)}  '
              f'closest_approach={d3.min():.3f}m @t={t[j]:.1f}s (signal={v[j]:.5f})  '
              f'<3m_samples={near.sum()}  max_signal_3m={vnear.max() if near.any() else 0:.5f}')
        if near.any():
            k = int(vnear.argmax())
            tk = t[near][k]
            pk = p[near][k]
            print(f'           peak_3m: t={tk:.1f}s pos={np.round(pk,3)} signal={vnear[k]:.5f}')


analyze('fleet-br9OLIAS', 'crosswind_neg (rise1_0 + rise1_1)')
analyze('fleet-zBEGFjab', 'neighbor (rise0_0 + rise0_1)')
