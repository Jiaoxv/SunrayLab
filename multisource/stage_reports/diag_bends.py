import json, sys
from pathlib import Path
d = Path(__file__).parent/'Sunray-Next/residential/station/results'/sys.argv[1]
ev = json.loads((d/'events.json').read_text())
print('bends (t, point):')
for e in ev:
    if e[1]=='bend': print(' ', round(e[0],1), [round(x,2) for x in e[2]['point']])
print('anomaly (t, u):', [(round(e[0],1), round(e[2]['u'],2)) for e in ev if e[1]=='anomaly'])
print('localized (t, point):', [(round(e[0],1), [round(x,2) for x in e[2]['point']]) for e in ev if e[1]=='localized'])