"""Public telemetry only. No design or simulator reference channel."""
import csv
def update(meta,d):
    if not (d/'instrument.csv').exists():
        live=type(d).home()/'sunray-lab'/d.name
        if not d.name.startswith('fleet-') or not (live/'instrument.csv').exists():return
        d=live
    import json
    try:events=json.loads((d/'events.json').read_text())
    except (OSError,ValueError):events=[]
    with (d/'instrument.csv').open() as f:
        rows=[]
        for row in csv.DictReader(f):
            try:rows.append([round(float(row['t']),3),round(float(row['signal']),5)])
            except (ValueError,TypeError):continue
    notes=[dict(t=t,p=p,wind=v.get('wind'),peak=v['value']) for t,k,v,p in events if k=='anomaly']
    meta.update(signal=rows,scans=notes,gases=[dict(t=t,points=[v['point']]) for t,k,v,p in events if k=='localized'])
    if 'decisions' not in meta:
        labels={'found':'发现主管','bend':'确认转角','anomaly':'异常复检','localized':'定位完成','uncertain':'复测存疑','joined':'闭环','complete':'返航'}
        meta.update(side='blind',decisions=[dict(t=t,label=labels[k]) for t,k,v,p in events if k in labels])
