"""Read a finished Connect.cmd test, using only Python's standard library."""
from pathlib import Path
import json,sys,re,statistics,math,csv
def verify(d):
    def get(name):return (d/name).read_text(encoding='utf8',errors='replace')
    def check(q,msg):
        if not q:raise ValueError(msg)
    check(get('vehicle.status').strip()=='SITL_EXIT=0','SITL test did not pass')
    g=json.loads(get('gazebo.json'))
    check(g['poses']>0 and g['sim_delta']>=5 and len(g['nonempty_counts'])>=12 and min(g['nonempty_counts'])>0,'incomplete Gazebo evidence')
    check('gyro_rad' in get('sensor_combined.txt') and 'arming_state' in get('vehicle_status.txt'),'missing uORB data')
    check(get('tilt.status').strip()=='TILT_EXIT=0','tilt acquisition')
    t=json.loads(get('tilt.json'))
    check(t['columns']==['valid','ground','height_band','near_pipe'],'schema')
    summary={}
    for angle in ('0','45','90'):
        frames=t['frames'][angle]
        check(len(frames)>=20 and all(0<=r[3]<=r[2]<=r[0] and 0<=r[1]<=r[0] for r in frames),'frame counts')
        hits=[]
        for r in csv.DictReader(get('first_'+angle+'.csv').splitlines()):
            x,y,z=[float(r[k]) for k in ('x','y','z')]
            check(all(map(math.isfinite,(x,y,z))),'bad point')
            hits.append(z)
        check(len(hits)==frames[0][0] and sum(.01<z<.14 for z in hits)==frames[0][2],'first cloud differs')
        summary[angle]=dict(frames=len(frames),mean=[statistics.mean(v) for v in zip(*frames)],with_hits=sum(r[-1]>0 for r in frames))
    return dict(vehicle=g,tilt=summary)
if __name__=='__main__':
    path=Path(sys.argv[1]) if len(sys.argv)>1 else max((Path(__file__).parent/'inspect').glob('connect-*'),key=lambda d:d.stat().st_mtime)
    print(json.dumps(verify(path),indent=2))
