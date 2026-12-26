"""Read-only sidecar for local Sunray SITL frame files. No actuators or ROS publication."""
import time, argparse, bisect, threading, webbrowser
from collections import Counter, deque
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from prepare import HERE,BASE
from verify import *
from policy12 import predict12,load12
OUT=HERE
def save(name,obj):
    (OUT/name).write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False),'utf8')
def table(name,rows):
    with (OUT/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
from vla_policy import encode,predict,COMMANDS,load
class Observer:
    def __init__(self,source):
        load()
        assert list(load12()["tasks"])==COMMANDS
        self.source=source
        self.t=[];self.positions=[];self.labels=[]
        self.pending=deque();self.scored=[];self.skips=Counter()
        self.last=-np.inf;self.received=0;self.latest=None
    def position(self,row):
        t=float(row['t']);p=[float(row[k]) for k in 'xyz']
        if not np.isfinite([t,*p]).all() or self.t and t<self.t[-1]:
            self.skips['bad_position']+=1;return
        self.t.append(t);self.labels.append(row['label']);self.positions.append(p)
        while self.pending and self.pending[0]['t']+1<=t:
            r=self.pending.popleft();a=r['t']
            i=bisect.bisect_right(self.t,a)-1;j=bisect.bisect_left(self.t,a+1)
            ts=self.t[i:j+1]
            if i<0 or max(np.diff(ts))>.35:
                self.skips['position_gap']+=1;continue
            y=[np.diff(np.interp([a,a+1],ts,col))[0] for col in np.array(self.positions[i:j+1]).T]
            self.scored.append(dict(**r,target=list(map(float,y)),score_t=t,original_cm=100*np.linalg.norm(np.subtract(y,r["original"])),velocity_cm=100*np.linalg.norm(np.subtract(y,r["velocity"])),error_cm=100*np.linalg.norm(np.subtract(y,r['pred']))))
    def frame(self,f):
        self.received+=1
        try:
            a=float(f['t']);td=float(f['td'])
            if not np.isfinite([a,td]).all() or a<=self.last:return self.reject('invalid_time')
            self.last=a
            i=bisect.bisect_right(self.t,a)-1
            if i<0:return self.reject('no_command')
            if self.t[-1]>=a+1:return self.reject('late_frame')
            cmd=TASKS.get(self.labels[i])
            if not cmd:return self.reject('unmapped')
            if a-self.t[i]>.35:return self.reject('stale_command')
            if td>a:return self.reject('future_depth')
            if a-td>.12:return self.reject('stale_depth')
            rgb,depth,v,q=(f[k] for k in ['rgb','depth','velocity','rotation'])
            if v.shape!=(3,) or q.shape!=(4,) or not .98<np.linalg.norm(q)<1.02:return self.reject('invalid_pose')
            start=time.perf_counter_ns()
            u=encode(rgb,depth,v,q)
            if u is None:return self.reject('bad_input')
            pred=predict12(u)[COMMANDS.index(cmd)]
            ms=(time.perf_counter_ns()-start)/1e6
            if not np.isfinite(pred).all():return self.reject('invalid_output')
            self.latest=dict(original=predict(u)[COMMANDS.index(cmd)].tolist(),velocity=v.tolist(),t=a,depth_lag_ms=(a-td)*1000,cmd=cmd,command_t=self.t[i],pred=pred.tolist(),ms=ms)
            self.pending.append(self.latest)
        except (KeyError,ValueError,TypeError,IndexError,OSError):self.reject('malformed')
    def reject(self,why):
        self.latest=None;self.skips[why]+=1
    def snapshot(self):
        rows=self.scored
        return dict(source=self.source,received=self.received,pending=len(self.pending),scored=len(rows),
            skips=dict(self.skips),latest=self.latest,previous=rows[-1] if rows else None,
            original_cm=np.mean([r["original_cm"] for r in rows]) if rows else None,velocity_cm=np.mean([r["velocity_cm"] for r in rows]) if rows else None,
            mean_cm=np.mean([r['error_cm'] for r in rows]) if rows else None,
            p50_ms=np.median([r['ms'] for r in rows]) if rows else None,
            p95_ms=np.percentile([r['ms'] for r in rows],95) if rows else None)
def replay(obs,d,tick=lambda:None):
    # Feed the estimator only records available at each simulated timestamp.
    with (d/'flight.csv').open() as f:
        rows=iter(csv.DictReader(f));row=next(rows,None)
        for p in sorted(d.glob('frame_*.npz')):
            with np.load(p) as frame:
                while row and float(row['t'])<=float(frame['t']):
                    obs.position(row);row=next(rows,None)
                obs.frame(frame);tick()
        while row:
            obs.position(row);row=next(rows,None)
        tick()
def watch(obs,d,flight,tick,stop):
    if (d/'exit.txt').exists():raise ValueError('已完成架次请使用回放模式')
    seen=set(d.glob('frame_*.npz'));used=0
    while not stop.is_set():
        try:
            with flight.open() as f:
                lines=f.readlines()
            if lines and not lines[-1].endswith('\n'):lines.pop()
            rows=list(csv.DictReader(lines))
        except FileNotFoundError:
            stop.wait(.1);continue
        if len(rows)<used:raise ValueError('telemetry log reset')
        pending=sorted(set(d.glob('frame_*.npz'))-seen)
        for p in pending:
            a=int(p.stem.split('_')[-1])/1000
            while used<len(rows) and float(rows[used]['t'])<=a:
                obs.position(rows[used]);used+=1
            try:
                with np.load(p) as f:obs.frame(f)
            except (OSError,ValueError,EOFError):obs.reject('unreadable')
            seen.add(p);tick()
        while used<len(rows):
            obs.position(rows[used]);used+=1
        tick()
        if (d/'exit.txt').exists():return
        stop.wait(.08)
def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--watch',type=Path);ap.add_argument('--flight',type=Path)
    ap.add_argument('--ros',action='store_true')
    ap.add_argument('--port',type=int,default=0);ap.add_argument('--no-browser',action='store_true');ap.add_argument('--audit',action='store_true')
    args=ap.parse_args()
    if args.ros and (args.watch or not args.flight or args.audit):ap.error('--ros requires --flight only')
    d=args.watch or ST/'results/fleet-k6lOa7AI'
    obs=Observer(('增量测试 · 历史记录' if args.watch and args.watch.name.startswith('vla_fixture_') else '本地仿真 · 增量监听') if args.watch else '历史记录 · 逐帧重放')
    if args.ros:obs.source='ROS 本地仿真 · 只读'
    if args.audit:
        assert not args.watch
        replay(obs,d)
        assert all(r['command_t']<=r['t'] and r['score_t']>=r['t']+1 for r in obs.scored)
        assert len(obs.scored)+len(obs.pending)+sum(obs.skips.values())==obs.received
        save('stream.json',obs.snapshot());table('stream_frames.csv',obs.scored);print(obs.snapshot());return
    state=obs.snapshot();stop=threading.Event()
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*a):pass
        def do_GET(self):
            if self.path not in ['/','/state']:return self.send_error(404)
            data=(OUT/'monitor.html').read_bytes() if self.path=='/' else json.dumps(state,ensure_ascii=False,allow_nan=False).encode()
            self.send_response(200);self.send_header('Content-Type',('text/html' if self.path=='/' else 'application/json')+'; charset=utf-8')
            self.send_header('Cache-Control','no-store');self.end_headers();self.wfile.write(data)
    def tick():
        nonlocal state
        state=obs.snapshot()
        if not args.watch and not args.ros:time.sleep(.03)
    def worker():
        try:
            if args.ros:
                from ros_input import listen
                listen(obs,args.flight,tick,stop)
            elif args.watch:watch(obs,d,args.flight or d/'flight.csv',tick,stop)
            else:replay(obs,d,tick)
            state.update(done=True)
            if args.watch or args.ros:
                suffix=time.time_ns()
                save(f'watch_{suffix}.json',state)
                if obs.scored:table(f'watch_{suffix}.csv',obs.scored)
        except Exception as e:state.update(error=str(e))
    with ThreadingHTTPServer(('127.0.0.1',args.port),Handler) as http:
        url='http://127.0.0.1:%d/'%http.server_port;print(url,flush=True)
        thread=threading.Thread(target=worker,daemon=True);thread.start()
        if not args.no_browser:webbrowser.open(url)
        try:http.serve_forever()
        except KeyboardInterrupt:stop.set();thread.join(4)
if __name__=='__main__':main()

