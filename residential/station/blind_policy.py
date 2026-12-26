"""Online facade exploration with no design, wall labels or turn counts."""
import numpy as np
from pipe_route import line,elbow,Rotation

def evidence(points,position,yaw,direction):
    if len(points)<100:return None
    p=Rotation.from_euler('z',-yaw).apply(position)
    q=points.copy()
    q=q[(q[:,0]>p[0]+1.1)&(q[:,0]<p[0]+6.6)&(q[:,2]>1.4)&(q[:,2]<3.8)]
    if len(q)<100:return None
    q[:,1]*=direction
    h=line(q)
    if not h or not 1.5<h['x']-p[0]<5.9:return None
    u=p[1]*direction
    c=elbow(q,h)
    if c and (not -.45<c['edge']-h['hi']<1.6 or c['edge']<u-.65):c=None
    return dict(x=h['x'],lo=h['lo'],hi=h['hi'],z=h['z'],u=float(u),edge=c['edge'] if c else None)

def choice(obs):
    if obs['edge'] is not None:return 'corner',obs['edge']
    free=obs['hi']-obs['u']
    if free<.35:return 'probe',obs['u']+.38
    return 'scan',obs['u']+min(2.65,max(.34,free-.35))

def world(yaw,sign,x,u,z):
    return Rotation.from_euler('z',yaw).apply([x,sign*u,z])

def closed(yaw,first,here,origin,heading0,sign):
    if np.cos(yaw-heading0)<.99:return False
    return (abs(here['x']-first['x'])<.65 and abs(here['z']-first['z'])<.24 and
        here['lo']-.18<=origin<=here['hi']+.18 and here['u']>origin-2.45)
