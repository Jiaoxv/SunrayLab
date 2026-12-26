"""Verify causal decisions and actual turn angles from post-flight records."""
import json,sys
from pathlib import Path
import numpy as np
from chain_display import insert

def check(events,legs,replayed,frames):
    seen=[e for e in events if e[1]=='frontier']
    routes=[e for e in events if e[1]=='route']
    turns=[e for e in events if e[1]=='turn']
    rows=[]
    for i,(when,_,h,_) in enumerate(seen):
        if i>=len(routes):break
        t,_,r,_=routes[i]
        votes=h['votes']
        causal=(len(votes)==3 and votes[0]<votes[1]<votes[2]==h['t']<=when<=t
                and all(round(v*1000) in frames for v in votes)
                and all(h[k]==r[k] for k in ('votes','action','point','next_yaw')))
        matching=i<len(replayed) and replayed[i]['kind']==h['action'] and np.linalg.norm(
            np.subtract(replayed[i]['point'],h['point']))<.25
        next_t=seen[i+1][0] if i+1<len(seen) else float('inf')
        target=h['next_yaw']
        executed=None
        if target is not None:
            forward=next((e for e in turns if t<e[0]<next_t),None)
            if forward:
                angle=next((a['yaw_deg'] for a in legs if a['t']==forward[0] and a['label']==forward[2]),None)
                if angle is not None:executed=angle
            ok=bool(executed is not None and abs(target-forward[2])<.001 and
                    abs((executed-np.degrees(target)+180)%360-180)<8 and
                    any(t<e[0]<forward[0] and e[1]=='elbow' for e in events))
        else:
            ok=r['target']=='return' and i==len(seen)-1 and h['action'] in ('drop','loop')
        rows.append(dict(side=r['side'],action=h['action'],target=r['target'],votes=votes,
            detection_s=when,decision_s=t,actual_yaw_deg=executed,causal=bool(causal),
            replay_matches=bool(matching),executed=ok))
    valid=bool(rows and len(rows)==len(seen)==len(routes)==len(replayed) and
        all(r['causal'] and r['replay_matches'] and r['executed'] for r in rows) and
        rows[-1]['target']=='return' and len(turns)==2*(len(rows)-1))
    return dict(route_verified=valid,steps=rows)

def audit(folder,dest):
    def load(name):return json.loads((dest/name).read_text())
    events=load('events.json')
    flight=load('exploration.json')
    proof=check(events,flight['legs'],load('topology.json')['events'],
                {int(p.stem[6:]) for p in folder.glob('frame_*.npz')})
    gap=next((t for t,k,_,_ in events if k=='base_gap'),None)
    base=[a for a in flight['legs'] if str(a['label']).endswith('_base_scan') and gap and a['t']>gap]
    proof['base_requested_s']=gap
    proof['base_height_m']=base[0]['actual'][2] if base else None
    proof['flight_verified']=flight['verified']
    proof['feed_ratio']=load('coverage.json')['groups']['Feed']['ratio']
    (dest/'chain.json').write_text(json.dumps(proof,indent=2))
    insert(dest)
    r=dest/'Report.html'
    html=r.read_text().split('<!--chain-->')[0]
    html+='<!--chain--><h2>转向与返航核验 · '+('通过' if proof['route_verified'] else '待复核')+'</h2>'
    html+='<p>按仿真时钟记录。发现转角后先完成回访和分层扫描，再核实弯头后执行转向。只允许进入已有通道。</p><table><tr><th>区段</th><th>确认时刻</th><th>选路时刻</th><th>下一步</th><th>参考航向</th><th>回放一致</th></tr>'
    names={'west':'西侧','north':'北侧','east':'东侧','return':'返航','hold':'停止扩展'}
    for a in proof['steps']:
        yaw='—' if a['actual_yaw_deg'] is None else "%.1f°"%a['actual_yaw_deg']
        html+='<tr>'+''.join('<td>'+v+'</td>' for v in [names[a['side']],"%.2f s"%a['detection_s'],
            "%.2f s"%a['decision_s'],names[a['target']],yaw,'是' if a['replay_matches'] else '否'])+'</tr>'
    html+='</table>'
    if base:html+='<p>检测到下接管底部观测不足，已降至 %.2f 米补扫。进气管整体几何可见率 %.2f%%。</p>'%(base[0]['actual'][2],100*proof['feed_ratio'])
    r.write_text(html)
    print(proof)
if __name__=='__main__':audit(*map(Path,sys.argv[1:]))
