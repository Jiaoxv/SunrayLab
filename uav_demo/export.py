import json,csv
from pathlib import Path
root=Path(__file__).parent
with (root/'flight.csv').open(encoding='utf-8-sig') as f:
    rows=list(csv.reader(f))[1:]
data=[[float(r[0]),r[1],*map(float,r[2:5])] for r in rows]
(root/'record.js').write_text('const record = '+json.dumps(data)+';',encoding='utf8')
print(len(data),data[-1])
