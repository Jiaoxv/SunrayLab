"""Local-only FastAPI ground station and portable replay exporter."""
import argparse,asyncio,base64,gzip,json,os,struct,sys,threading,time,traceback
from pathlib import Path
from fastapi import FastAPI,WebSocket,WebSocketDisconnect,HTTPException
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
import uvicorn
from reconstruct import Incremental
from features import features
ROOT=Path(__file__).resolve().parent
WEB=ROOT/'web'
def get_json(path,default):
    try:return json.loads(path.read_text())
    except (OSError,ValueError):return default

class Feed:
    # Legacy launchers publish exit.txt before their final copy. Keep draining
    # until both frames and metadata have stayed unchanged for this interval.
    finish_grace=5.0
    def __init__(self,folder):
        self.folder=folder
        self.chunks=[];self.processed=set();self.mapping=Incremental()
        self.done=False;self.error=None;self.details={}
        self.last=None;self.records_signature=None;self.revision=0
    def record_signature(self):
        paths=[self.folder/name for name in ('pad.json','gas.json','alerts.json',
            'mission.json','tracks.csv','instrument.csv','events.json')]
        if self.folder.name.startswith('fleet-'):
            live=Path.home()/'sunray-lab'/self.folder.name
            paths.extend(live/name for name in ('instrument.csv','events.json'))
        result=[]
        for path in paths:
            try:
                stat=path.stat();result.append((str(path),stat.st_mtime_ns,stat.st_size))
            except OSError:pass
        return tuple(result)
    def update(self):
        pending=sorted(set(self.folder.glob('frame_*.npz'))-self.processed)
        for f in pending:
            chunk=self.mapping.integrate(f)
            self.chunks.append(chunk);self.processed.add(f)
        finished=(self.folder/'exit.txt').is_file()
        signature=self.record_signature()
        if pending or self.last!=finished or signature!=self.records_signature:
            pad=get_json(self.folder/'pad.json',{})
            gas=get_json(self.folder/'gas.json',{})
            # Source labels and score-only records are intentionally excluded.
            self.details=dict(run=self.folder.name,side=pad.get('side','local'),
                segments=features(self.folder/'tracks.csv'),points=gas.get('points',[]),
                gasT=gas.get('observed_at',0),complete=finished,
                success=finished and (self.folder/'exit.txt').read_text().strip()=='0')
            if (self.folder/'alerts.json').exists() or (self.folder/'mission.json').exists():
                self.details.update(side='adaptive',gases=get_json(self.folder/'alerts.json',[]),segments=[])
            from station_stream import update
            update(self.details,self.folder)
            self.last=finished;self.records_signature=signature;self.revision+=1
        return finished
    def run(self):
        try:
            revision=-1;stable=None
            while True:
                finished=self.update();now=time.monotonic()
                if not finished:
                    stable=None
                elif revision!=self.revision:
                    revision=self.revision;stable=now
                elif stable is not None and now-stable>=self.finish_grace:
                    break
                time.sleep(.22)
            self.update()
            if self.chunks:self.mapping.export(self.folder/'map')
        except Exception as e:
            self.error=str(e);traceback.print_exc()
        finally:self.done=True
    def portable(self,target):
        self.update()
        if not self.chunks:raise ValueError('no frames collected')
        self.write_output(target)
    def write_output(self,target):
        target.mkdir(parents=True,exist_ok=True)
        self.mapping.export(target)
        html=(WEB/'index.html').read_text()
        for file in ['vendor/three.js','vendor/vue.js','ui.js']:
            code=(WEB/file).read_text().replace('</script','<\\/script')
            html=html.replace('<script src="'+file+'"></script>','<script>'+code+'</script>')
        html=html.replace('<link rel="stylesheet" href="ui.css">','<style>'+(WEB/'ui.css').read_text()+'</style>')
        packed=b''.join(struct.pack('<I',len(b))+b for b in self.chunks)
        data=base64.b64encode(gzip.compress(packed,compresslevel=3)).decode()
        payload='<script>window.archive="'+data+'";window.meta='+json.dumps(self.details).replace('<','\\u003c')+'</script>'
        (target/'Station.html').write_text(html.replace('<!-- archive -->',payload))
        (target/'observations.json').write_text(json.dumps(self.details,indent=2))
        print(target,len(self.chunks),'frames,',len(self.mapping.seen),'points,',len(self.mapping.simplices),'triangles',flush=True)

def app_for(feed):
    from contextlib import asynccontextmanager
    @asynccontextmanager
    async def lifespan(app):
        threading.Thread(target=feed.run,daemon=True).start()
        yield
    app=FastAPI(lifespan=lifespan,docs_url=None,redoc_url=None,openapi_url=None)
    @app.get('/status')
    def status():
        return dict(frames=len(feed.chunks),done=feed.done,error=feed.error,run=feed.folder.name)
    @app.get('/map/{name}')
    def download(name:str):
        if not feed.done or name not in ('Survey.glb','Survey.ply','trajectory.json') or not (feed.folder/'map'/name).is_file():
            raise HTTPException(status_code=404)
        return FileResponse(feed.folder/'map'/name,filename=name)
    @app.websocket('/frames')
    async def ws(sock:WebSocket):
        if sock.headers.get('origin') not in (None,'http://'+sock.headers.get('host','')):
            await sock.close(code=1008);return
        await sock.accept()
        try:index=int(sock.query_params.get('after','0'))
        except ValueError:
            await sock.close(code=1008);return
        if index<0 or index>len(feed.chunks):
            await sock.close(code=1008);return
        last_revision=-1
        try:
            while True:
                revision=feed.revision
                if revision!=last_revision:
                    await sock.send_json(feed.details);last_revision=revision
                while index<len(feed.chunks):
                    await sock.send_bytes(feed.chunks[index]);index+=1
                if feed.done:
                    await sock.send_json(dict(feed.details,done=True,error=feed.error))
                    await sock.close();return
                await asyncio.sleep(.14)
        except (WebSocketDisconnect,RuntimeError,ConnectionError):return
    from defect_service import attach
    attach(app)
    app.mount('/',StaticFiles(directory=WEB,html=True))
    return app

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--run',type=Path,required=True)
    ap.add_argument('--export',type=Path)
    ap.add_argument('--port',type=int,default=8815)
    args=ap.parse_args()
    feed=Feed(args.run.resolve())
    if not feed.folder.is_dir():ap.error('flight folder missing')
    if args.export:feed.portable(args.export)
    else:uvicorn.run(app_for(feed),host='127.0.0.1',port=args.port,log_level='info')
