import numpy as np, csv

base = '/mnt/c/Users/111/Doubao/chats/2026-12-22/new-chat-1/Sunray-Next/residential/station/results/'

def load_inst(run):
    with open(base + run + '/instrument.csv') as fh:
        r = list(csv.reader(fh))
    hdr = r[0]
    data = np.array([[float(x) for x in row] for row in r[1:]])
    return hdr, data

# neighbor: north wall scan is between t~84 (free_enter north) and t~107 (anomaly)
for run, t0, t1, wall in [
    ('fleet-APRkVBB1', 84.0, 107.5, 'north(neighbor wrapped)'),
    ('fleet-yLVhgHeb', None, None, 'crosswind_pos'),
    ('fleet-Y4rmXiOC', None, None, 'crosswind_neg'),
]:
    hdr, data = load_inst(run)
    t, x, y, z, s = data.T
    # north wall: y > 4.0 (drone flies y~5.3)
    mask = (y > 4.0) & (s > 0.0005)
    print('=====', run, wall, '=====')
    if mask.sum() == 0:
        print('  no north-wall signal')
        continue
    xs = x[mask]; ss = s[mask]; ts = t[mask]
    order = np.argsort(xs)
    xs = xs[order]; ss = ss[order]
    print('  n points', len(xs), 'x range %.2f..%.2f' % (xs.min(), xs.max()))
    # print profile: bucket by x
    edges = np.arange(-17, -2, 0.5)
    for i in range(len(edges)-1):
        m = (xs >= edges[i]) & (xs < edges[i+1])
        if m.sum():
            print('   x=[%.1f,%.1f) max=%.4f n=%d' % (edges[i], edges[i+1], ss[m].max(), m.sum()))
