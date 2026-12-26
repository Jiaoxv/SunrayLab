import numpy as np, csv

base = '/mnt/c/Users/111/Doubao/chats/2026-12-22/new-chat-1/Sunray-Next/residential/station/results/'

for run in ['fleet-Gbla8gR3']:
    with open(base + run + '/instrument.csv') as fh:
        r = list(csv.reader(fh))
    data = np.array([[float(x) for x in row] for row in r[1:]])
    t, x, y, z, s = data.T
    mask = (x < -15) & (s > 0.0003)
    ys = y[mask]; ss = s[mask]
    print('=== west wall signal vs y (full) ===')
    edges = np.arange(-2.6, 3.6, 0.3)
    for i in range(len(edges)-1):
        m = (ys >= edges[i]) & (ys < edges[i+1])
        if m.sum():
            print('  y=[%.1f,%.1f) max=%.4f n=%d' % (edges[i], edges[i+1], ss[m].max(), m.sum()))
