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
    if obs['edge'] is not None:
        # A corner may become visible in the RGB-D cloud well before the drone
        # reaches it. Only commit to the bend once the corner is within one
        # scan step; otherwise keep scanning toward it so that sources sitting
        # between the current position and the corner are not skipped.
        gap=obs['edge']-obs['u']
        if gap<=2.7:return 'corner',obs['edge']
        return 'scan',obs['u']+min(2.65,max(.34,gap-.3))
    free=obs['hi']-obs['u']
    if free<.35:return 'probe',obs['u']+.38
    return 'scan',obs['u']+min(2.65,max(.34,free-.35))

def world(yaw,sign,x,u,z):
    return Rotation.from_euler('z',yaw).apply([x,sign*u,z])

def closed(yaw,first,here,origin,heading0,sign):
    if np.cos(yaw-heading0)<.99:return False
    # The fitted header x can shift between the gas pipe and the building facade
    # behind it as the drone re-approaches the start wall from the far side, so
    # tolerate that ambiguity; the heading, height, origin and scan-position
    # checks still pin the drone to the exact start segment.
    return (abs(here['x']-first['x'])<1.3 and abs(here['z']-first['z'])<.24 and
        here['lo']-.18<=origin<=here['hi']+.18 and here['u']>origin-2.45)
