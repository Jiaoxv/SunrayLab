"""Validate the stationary ROS test and classify first-frame hits in world coordinates."""
from pathlib import Path
from math import isfinite,hypot
import json,sys
base=Path(__file__).resolve().parent
def audit(path):
    def load(p):return json.loads(p.read_text(encoding='utf8'))
    rig=load(path/'rig.json')
    pts=load(path/'ray_hits.json')
    scene=load(base/'results/trial-SJmvN3qj/static/summary.json')
    if (path/'vendor.status').read_text().strip()!='VENDOR_RIG=0':raise ValueError('rig status')
    if not rig['goal_sent'] or rig['non_empty_frames']<12 or rig['valid_splines']<1:raise ValueError('incomplete')
    if len(pts)!=rig['points'][0] or not all(len(p)==3 and all(map(isfinite,p)) for p in pts):raise ValueError('cloud')
    curve=rig['first_control_points'][0]
    if len(curve)<4 or not all(len(p)==3 and all(map(isfinite,p)) for p in curve):raise ValueError('spline')
    hits=[0]*len(scene['obstacles'])
    for x,y,z in pts:
        distances=[abs(hypot(x-a,y-b)-r) for a,b,r in scene['obstacles']]
        if min(distances)<.012 and 0<=z<=1.51:hits[distances.index(min(distances))]+=1
    return dict(frames=rig['non_empty_frames'],splines=rig['valid_splines'],controls=len(curve),first_frame_points=len(pts),near_cylinder_wall=hits,z_min=min(p[2] for p in pts),z_max=max(p[2] for p in pts),in_pipe_height_band=sum(.010<p[2]<.14 for p in pts))
if __name__=='__main__':
    d=Path(sys.argv[1]) if len(sys.argv)>1 else base/'inspect/resume-5HTClCTM'
    print(json.dumps(audit(d),indent=2))
