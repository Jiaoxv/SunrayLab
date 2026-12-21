"""Offline consistency checks for the two archived Gazebo trials. Python 3.8+, standard library."""
import csv,json,sys,zipfile
from math import hypot,isfinite,dist
from pathlib import Path
from xml.etree import ElementTree as ET

def check(ok,reason):
    if not ok:raise ValueError(reason)
def read(p):
    return json.loads(p.read_text(encoding='utf8'))
def rows(p):
    with p.open(newline='',encoding='utf8') as f:return list(csv.DictReader(f))
def segment(o,a,b):
    dx=b[0]-a[0];dy=b[1]-a[1]
    t=max(0,min(1,((o[0]-a[0])*dx+(o[1]-a[1])*dy)/max(1e-20,dx*dx+dy*dy)))
    return hypot(o[0]-a[0]-t*dx,o[1]-a[1]-t*dy)
def audit(d):
    cfg=read(Path(__file__).parent/'core/config/scene.json')
    world=ET.parse(d/'scanned.world')
    radius=float(world.findtext(".//model[@name='patrol']//sphere/radius"))
    obs=[]
    for model in world.findall('.//model'):
        if model.get('name','').startswith('obstacle_'):
            obs.append([*map(float,model.findtext('pose').split()[:2]),float(model.findtext('.//cylinder/radius'))])
    if d.name=='surprise':obs.append([3.3,1.5,.15])
    summary=read(d/'summary.json')
    check(len(obs)==3+(d.name=='surprise') and obs==summary['obstacles'],'world')
    phys=[[float(r[k]) for k in ['time','x','y','z']] for r in rows(d/'physics.csv')]
    for i,r in enumerate(phys):
        check(all(map(isfinite,r)) and abs(r[0]-i*.02)<1e-6 and .5<r[3]<1.6,'clock/altitude')
    path=[r[1:3] for r in phys]
    margins=[min(segment(o,path[i],path[i+1]) for i in range(450 if j==3 else 0,len(path)-1))-radius-o[2] for j,o in enumerate(obs)]
    check(min(margins)>0 and abs(min(margins)-summary['audit']['min_clearance_m'])<1e-7,'clearance')
    events=read(d/'events.json')
    hits=[r for r in events if r[1]=='arrive']
    check([r[2] for r in hits]==list(range(8)),'arrival order')
    for r,g in zip(hits,cfg['pipe']+read(d/'first_fit.json')['reviews']):
        check(dist(path[round(r[0]*50)],g)<.04501,'goal distance')
    if len(obs)==4:
        ix=next(i for i,r in enumerate(events) if r[:2]==[9.,'scan'] and dist(r[2:4],obs[-1][:2])<.005)
        check(events[ix+1][:3]==[9.,'plan',3] and events[ix+1][-1]==4,'unexpected obstacle replan')
    rays=rows(d/'rays.csv');tracks=rows(d/'tracks.csv')
    with zipfile.ZipFile(d/'scan_samples.npz') as z:
        check(z.testzip() is None and len(z.namelist())==len(rays)==summary['scans'],'point cloud archive')
    # rospy.Time.from_sec truncates floating-point seconds to integer nanoseconds.
    stamps=sorted(set(int(r['t_ns']) for r in tracks))
    check(len(stamps)==len(rays) and all(abs(a-round((float(r['t'])+1)*1e9))<=1 for a,r in zip(stamps,rays)),'PCL frame stamps')
    check(any(r['observed']=='1' for r in tracks),'no observed cylinder')
    final=sorted(read(d/'final_fit.json')['arcs_m'])
    errors=[abs(x-y) for x,y in zip(final,sorted(cfg['source_arcs']))]
    check(len(final)==len(errors)==2 and max(errors)<=.25,'source matching')
    check(abs(phys[-1][0]-summary['duration'])<1e-5,'duration')
    return dict(case=d.name,samples=len(path),duration_s=phys[-1][0],clearance_m=margins,arrivals=len(hits),cloud_frames=len(rays),source_errors_m=errors)
if __name__=='__main__':
    root=Path(sys.argv[1]) if len(sys.argv)>1 else Path(__file__).parent/'results/trial-SJmvN3qj'
    print(json.dumps([audit(root/case) for case in ('static','surprise')],indent=2))
