"""Visibility routing when tracking error puts the start just inside a buffer."""
import numpy as np
from planner import route
from scene import clearance

def safe_route(x,goal,obs):
    if not len(obs):return [goal.copy()]
    dist=np.linalg.norm(x-obs[:,:2],axis=1)
    j=int(np.argmin(dist-obs[:,2]))
    if dist[j]>=obs[j,2]+.25:return route(x,goal,obs,.25)
    if dist[j]<=obs[j,2]+.15:raise ValueError('body envelope intersects pillar')
    # Escape radially without entering any other expanded circle.
    end=obs[j,:2]+(x-obs[j,:2])*(obs[j,2]+.31)/dist[j]
    others=np.delete(obs,j,axis=0)
    if len(others) and clearance(np.array([x,end]),others,.25)<=0:
        raise ValueError('blocked outward step')
    return [end]+route(end,goal,obs,.25)
