"""Reject implausible floor jumps and recover a horizontal floor from deep returns."""
from slam import floor_plane,np

def floor(points,prior=None):
    plane=floor_plane(points,prior)
    if prior is None or prior<2.:return plane
    if plane is not None and abs(-plane[2]-prior)<.075:return plane
    # At canopy level the densest band may be above the floor. Test only a
    # footprint supported by multiple rays close to the predicted elevation.
    band=points[(np.abs(points[:,2]+prior)<.145)&(np.linalg.norm(points[:,:2],axis=1)<10)]
    if len(band)<16:return None
    h=-band[:,2]
    for center in np.percentile(h,[91,75,50]):
        q=band[abs(h-center)<.042]
        if len(q)<15:continue
        A=np.c_[q[:,:2],np.ones(len(q))]
        if np.linalg.svd(q[:,:2]-q[:,:2].mean(axis=0),compute_uv=False)[-1]<1.:continue
        coef=np.linalg.lstsq(A,q[:,2],rcond=None)[0]
        if abs(coef[2]+prior)>.09 or np.linalg.norm(coef[:2])>.025:continue
        if np.median(abs(A@coef-q[:,2]))>.016:continue
        return coef
    return None
