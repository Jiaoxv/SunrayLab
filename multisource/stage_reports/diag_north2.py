import numpy as np

base = '/mnt/c/Users/111/Doubao/chats/2026-12-22/new-chat-1/Sunray-Next/residential/station/results/'

def load(run):
    return np.load(base + run + '/volume.npz')

# understand grid
f = load('fleet-APRkVBB1')
origin = f['origin']; h = float(f['h']); c = f['c']; solid = f['solid']; wind = f['wind']; srcs = f['sources']
print('origin', origin, 'h', h, 'c.shape', c.shape)
print('wind', wind, 'sources', srcs)
# axis ranges
for ax, n in enumerate(c.shape):
    lo = origin[ax]; hi = origin[ax] + n*h
    print('axis', ax, 'range', lo, '..', hi, 'n', n)
# world -> grid index
def gi(p):
    return tuple(int(round((p[a]-origin[a])/h)) for a in range(3))

# north wall: y = 3.6 (pipe). Find which y-index.
y_n = 3.6
iy = int(round((y_n - origin[1])/h))
print('north wall y-index', iy, 'y=', origin[1]+iy*h)

def north_profile(c, iy, z_lo=0, z_hi=10):
    slab = c[:, iy, :]  # (x, z)
    # horizontal profile = max over z
    return slab.max(axis=1), slab

for run in ['fleet-APRkVBB1', 'fleet-yLVhgHeb', 'fleet-Y4rmXiOC', 'fleet-m3uCHaaf']:
    f = load(run)
    c = f['c']; origin = f['origin']; h = float(f['h'])
    wind = f['wind']; srcs = f['sources']
    iy = int(round((3.6 - origin[1])/h))
    prof, slab = north_profile(c, iy)
    xs = origin[0] + np.arange(c.shape[0])*h
    # report top few x positions with high concentration
    order = np.argsort(prof)[::-1][:8]
    print('=====', run, 'wind', wind, '=====')
    for ix in order:
        if prof[ix] < 0.005: break
        print('   x=%.2f  cmax=%.4f' % (xs[ix], prof[ix]))
    # vertical profile at the x with max concentration
    ixmax = int(np.argmax(prof))
    zcol = slab[ixmax, :]
    zs = origin[2] + np.arange(c.shape[2])*h
    nz = int(np.argmax(zcol))
    print('   max at x=%.2f zpeak=%.2f  (zcol top: %.3f)' % (xs[ixmax], zs[nz], zcol.max()))
