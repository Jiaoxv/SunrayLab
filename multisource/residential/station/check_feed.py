"""Read every live packet and check ordering, append offsets and triangle indices."""
import asyncio,websockets,json,sys,time
import numpy as np
async def check(url):
    i=n=f=0
    first=last=None
    start=time.monotonic()
    async with websockets.connect(url,max_size=16000000,close_timeout=2) as ws:
        async for data in ws:
            if isinstance(data,str):
                report=json.loads(data)
                if report.get('error'):raise RuntimeError(report['error'])
                continue
            k=int.from_bytes(data[:4],'little')+4
            meta=json.loads(data[4:k])
            assert i==meta['i'] and n+meta['n']==meta['count'] and f+meta['nf']==meta['faces']
            assert len(data)==k+16*meta['n']+12*meta['nf']
            if meta['nf']:
                a=np.frombuffer(data,dtype='<u4',offset=k+meta['n']*16)
                assert np.max(a)<meta['count']
            assert last is None or meta['t']>last
            if first is None:first=meta['t']
            i+=1;n=meta['count'];f=meta['faces'];last=meta['t']
    assert i and report.get('done')
    print(json.dumps(dict(frames=i,points=n,triangles=f,first=first,last=last,run=report['run'],
        wall_seconds=round(time.monotonic()-start,3),passed=True)))
if __name__=='__main__':asyncio.run(check('ws://127.0.0.1:8815/frames'))
