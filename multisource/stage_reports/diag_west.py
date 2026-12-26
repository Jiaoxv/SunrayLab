import numpy as np, csv, json

base = '/mnt/c/Users/111/Doubao/chats/2026-12-22/new-chat-1/Sunray-Next/residential/station/results/'

run = 'fleet-Gbla8gR3'
# fixture risers
fix = json.load(open(base + run + '/fixture.json'))
print('edges (main pipes):')
for e in fix['edges']:
    if e['id'].startswith('main'):
        print('  ', e['id'], e['a'], e['b'])

# instrument: west wall segment (drone x ~ -16 to -19, i.e., west wall when yaw around 2pi)
with open(base + run + '/instrument.csv') as fh:
    r = list(csv.reader(fh))
hdr = r[0]
data = np.array([[float(x) for x in row] for row in r[1:]])
t, x, y, z, s = data.T

# west wall: x < -15 (west side)
mask = (x < -15) & (s > 0.0005)
print('\nwest wall signal profile (bucketed by world y):')
xs = x[mask]; ys = y[mask]; ss = s[mask]
edges = np.arange(-2.5, 2.0, 0.4)
for i in range(len(edges)-1):
    m = (ys >= edges[i]) & (ys < edges[i+1])
    if m.sum():
        print('  y=[%.1f,%.1f) max=%.4f n=%d' % (edges[i], edges[i+1], ss[m].max(), m.sum()))
