import numpy as np, json

base = '/mnt/c/Users/111/Doubao/chats/2026-12-22/new-chat-1/Sunray-Next/residential/station/results/'

def load(run):
    d = base + run
    f = np.load(d + '/volume.npz')
    keys = {}
    for k in f.files:
        keys[k] = f[k]
    return keys

for run in ['fleet-APRkVBB1', 'fleet-yLVhgHeb', 'fleet-Y4rmXiOC']:
    print('=====', run, '=====')
    k = load(run)
    for name, a in k.items():
        print(' ', name, a.shape, a.dtype, ('min/max %.4f/%.4f' % (a.min(), a.max()) if a.dtype.kind in 'fi' and a.size else ''))
    # instrument.csv columns?
