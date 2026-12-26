"""Cross-wall falloff of the neighbor plume at its peak y."""
import numpy as np
from pathlib import Path

d = Path(r'C:\Users\111\Doubao\chats\2026-12-22\new-chat-1\Sunray-Next\residential\station\results\fleet-zBEGFjab')
with np.load(d / 'volume.npz') as f:
    c = f['c']; origin = f['origin']; h = float(f['h'])
shape = c.shape
y = -0.6
z = 3.2
j = int(round((y - origin[1]) / h - 0.5))
k = int(round((z - origin[2]) / h - 0.5))
print(f'=== neighbor plume cross-wall falloff at y={y}, z={z} (grid j={j}, k={k}) ===')
for x in np.arange(-20.0, -15.0, 0.3):
    i = int(round((x - origin[0]) / h - 0.5))
    cv = float(c[i, j, k]) if 0 <= i < shape[0] else np.nan
    print(f'  x={x:6.2f} ({(x+16.42):+.2f}m from wall)  c={cv:.5f}')
