"""East-wall patrol signal diagnosis for dev_east_adj (fleet-yuES7eL4)."""
import json
import numpy as np
from pathlib import Path
RES = Path(__file__).parent / 'Sunray-Next/residential/station/results'
d = RES/'fleet-yuES7eL4'
ref = np.loadtxt(d/'reference.csv', delimiter=',', skiprows=1)
ins = np.loadtxt(d/'instrument.csv', delimiter=',', skiprows=1)
ev = json.loads((d/'events.json').read_text())
t = ins[:,0]
truth = np.stack([np.interp(t, ref[:,0], ref[:,k]) for k in (1,2,3)],1)
tx,ty,tz = truth.T
v = ins[:,4]
# east wall: drone x ~ -0.98 (east of wall x=-2.676), y in [-2.5, 4]
m = (tx > -2.0) & (tx < 0.5) & (ty > -2.6) & (ty < 4.2)
idx = np.flatnonzero(m); idx = idx[np.argsort(t[idx])]
print('east wall patrol samples (time ordered), true y / standoff / z / signal:')
print('sources: rise2_1 y=1.106, rise2_2 y=0.058 (wall x=-2.676)')
for i in idx:
    if -2.0 < ty[i] < 3.0:
        print(f'  t={t[i]:6.1f} y={ty[i]:6.2f} stand_x={tx[i]+2.676:+.2f} z={tz[i]:.2f} v={v[i]:.4f}')
print('max signal on east wall patrol:', v[m].max() if m.sum() else None)
print('anomaly events:', [(round(e[0],1), e[2].get('u')) for e in ev if e[1]=='anomaly'])
print('found:', [(round(e[0],1), round(e[2]['yaw'],2), e[2]['sign']) for e in ev if e[1]=='found'])
print('bends:', [(round(e[0],1), [round(x,2) for x in e[2]['point']]) for e in ev if e[1]=='bend'])