import numpy as np
def obstruction(pts,unit,reach):
    # Check a swept horizontal corridor in the actual travel direction.
    if len(pts)<5:return False
    x,y,z=pts.T
    along=unit[0]*x+unit[1]*y
    cross=unit[0]*y-unit[1]*x
    hit=(along>.27)&(along<reach)&(abs(cross)<.73)&(z>-.72)&(z<.52)
    return bool(hit.sum()>=5 and np.ptp(z[hit])>.13)

def settled(err,along,speed):
    return np.linalg.norm(err)<.18 and abs(err[along])<.055 and abs(speed)<.115
